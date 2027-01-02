/**
 * UC-SLAM node core, shared by the ROS 1 node (ros/ros1) and the ROS 2 node (ros/ros2). No ROS dependency.
 *
 * It owns the ORB_SLAM3::System and one worker thread, the only caller of Track*. The ROS layer pushes images and
 * IMU samples, receives one result per tracked frame, and forwards live depth both ways (docs: ros/README.md).
 *
 * Rules (from the benchmark example mono_inertial_euroc.cc):
 *  - IMU samples are kept only with a stamp strictly greater than the last accepted one (two equal stamps give a division
 *    by zero in the preintegration). Before a frame is tracked, the worker waits until an IMU sample at or after
 *    the image stamp has arrived (imu_wait_ms), then passes every sample with t <= t_image.
 *  - IMU gap fill (imu_fill_gap_ms, off by default): a new sample more than imu_fill_gap_ms after the last kept one
 *    is preceded by samples every imu_fill_period_ms, linearly interpolated between the two real samples. It is the
 *    rule of scripts/openloris_convert.py (fill_imu_gaps), which the paper applied offline to the OpenLORIS-Scene
 *    IMU stream (docs/protocol.md). A frame interval with fewer than two samples makes the base system skip the
 *    preintegration of that frame and crash later. Gaps over imu_fill_max_ms (default 1 s) are not filled and are
 *    counted in imu_fill_skipped: such a jump is a clock jump or a bad stamp, and filling it could need billions of
 *    samples. The fill runs when the sample after the gap arrives. The worker waits only imu_wait_ms for that
 *    sample, so a gap is filled in time for the frames inside it only when it is shorter than about imu_wait_ms.
 *  - Short frames (always on): after the first tracked frame, a frame with fewer than two IMU samples since the last
 *    tracked frame is not tracked (imu_short_frames). Its samples stay queued for the next frame. So a gap longer
 *    than imu_wait_ms, with or without the fill, costs the frames inside it but never reaches Track*.
 *  - A frame older than the last tracked one is dropped (it would clear the IMU queue and start a new map).
 *  - The time passed to Track* is double(stamp_ns) / 1e9, computed once by StampToSec. The same double keys the
 *    image ring, the depth request and the depth map, so PriorNet matches them to the nanosecond.
 *  - The settings file must hold File.version "1.0", otherwise System builds no Settings and no PriorNet and the
 *    depth factor stays off without an error.
 */
#ifndef UCSLAM_NODE_CORE_H
#define UCSLAM_NODE_CORE_H

#include "System.h"
#include "ImuTypes.h"
#include "PriorNet.h"

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <sophus/se3.hpp>

#include <sys/stat.h>
#include <unistd.h>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace ucslam_node
{

inline double StampToSec(int64_t stamp_ns) { return double(stamp_ns) / 1e9; }

// File.version "1.0" and an existing file. Returns an error message, empty when the file is fine.
inline std::string CheckSettingsFile(const std::string& path)
{
    std::ifstream f(path.c_str());
    if(!f)
        return "cannot open settings file " + path;
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if(!fs.isOpened())
        return "cannot parse settings file " + path;
    cv::FileNode v = fs["File.version"];
    if(v.empty() || !v.isString() || v.string() != "1.0")
        return "settings file " + path + " has no File.version: \"1.0\"; UC-SLAM would run without its depth factor";
    return std::string();
}

// IMU.T_b_c1 of the settings file: the left camera in the IMU (body) frame.
inline bool ReadTbc(const std::string& path, Sophus::SE3f& Tbc)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    cv::Mat T;
    fs["IMU.T_b_c1"] >> T;
    if(T.empty() || T.rows != 4 || T.cols != 4)
        return false;
    T.convertTo(T, CV_32F);
    Eigen::Matrix3f R;
    Eigen::Vector3f t;
    for(int r = 0; r < 3; r++)
    {
        for(int c = 0; c < 3; c++)
            R(r, c) = T.at<float>(r, c);
        t(r) = T.at<float>(r, 3);
    }
    Eigen::Quaternionf q(R);
    q.normalize();
    Tbc = Sophus::SE3f(q, t);
    return true;
}

// One scalar of the settings file as text ("" when missing). Strings come without quotes.
inline std::string ReadSettingString(const std::string& path, const std::string& key)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if(!fs.isOpened())
        return std::string();
    cv::FileNode n = fs[key];
    if(n.empty())
        return std::string();
    if(n.isString())
        return n.string();
    if(n.isInt())
        return std::to_string((int)n);
    if(n.isReal())
    {
        std::ostringstream o;
        o << (double)n;
        return o.str();
    }
    return std::string();
}

// An absolute path: a relative one is taken from the current directory. The node changes into output_dir before
// System opens its files, so every path must be absolute by then.
inline std::string AbsolutePath(const std::string& p)
{
    if(p.empty() || p[0] == '/')
        return p;
    char buf[4096];
    if(!getcwd(buf, sizeof(buf)))
        return p;
    return std::string(buf) + "/" + p;
}

// Least map time for the inertial refinements of the base system: VIBA 2 after 15 s for both modes, and the scale
// refinements up to 75.5 s for monocular-inertial (LocalMapping::Run). The base system counts only the time with more
// than 5 cm of motion between keyframes, so VIBA 2 can come much later. See Settling.
inline double SettlingMapTime(bool stereo) { return stereo ? 16.0 : 76.0; }

// mkdir -p. Returns an error message, empty on success.
inline std::string MakeDirs(const std::string& path)
{
    if(path.empty())
        return std::string();
    std::string cur;
    std::stringstream ss(path);
    std::string part;
    if(path[0] == '/')
        cur = "/";
    while(std::getline(ss, part, '/'))
    {
        if(part.empty())
            continue;
        cur += part + "/";
        if(::mkdir(cur.c_str(), 0775) != 0 && errno != EEXIST)
            return "cannot create directory " + cur + ": " + std::strerror(errno);
    }
    return std::string();
}

// Copies the settings file to out with the given scalar keys replaced: their "Key: value" lines are dropped and
// the new lines appended at the end. Values are YAML text (strings in double quotes). The node runs System on
// this copy, so the file that was used stays next to the trajectories. Returns an error message.
inline std::string WriteSettingsWithOverrides(const std::string& in,
                                              const std::vector<std::pair<std::string, std::string> >& kv,
                                              const std::string& out)
{
    std::ifstream f(in.c_str());
    if(!f)
        return "cannot open settings file " + in;
    std::ofstream o(out.c_str());
    if(!o)
        return "cannot write settings file " + out;
    std::string line;
    while(std::getline(f, line))
    {
        size_t b = line.find_first_not_of(" \t");
        bool drop = false;
        for(size_t i = 0; i < kv.size() && b != std::string::npos; i++)
        {
            const std::string& k = kv[i].first;
            if(line.compare(b, k.size(), k) == 0)
            {
                size_t c = line.find_first_not_of(" \t", b + k.size());
                if(c != std::string::npos && line[c] == ':')
                    drop = true;
            }
        }
        if(!drop)
            o << line << "\n";
    }
    o << "\n# Set by the UC-SLAM ROS node\n";
    for(size_t i = 0; i < kv.size(); i++)
        o << kv[i].first << ": " << kv[i].second << "\n";
    return o.good() ? std::string() : "write error on " + out;
}

struct Options
{
    std::string vocabulary;               // ORBvoc.txt
    std::string settings;                 // UC-SLAM settings YAML (File.version "1.0")
    bool stereo = false;                  // false: mono-inertial, true: stereo-inertial
    bool viewer = false;
    double imu_wait_ms = 50.0;            // wait for an IMU sample at or after the image stamp
    double imu_time_offset_s = 0.0;       // added to every IMU stamp (camera-IMU offset from calibration)
    double imu_fill_gap_ms = 0.0;         // fill IMU gaps longer than this. 0: off
    double imu_fill_period_ms = 5.0;      // spacing of the filled samples
    double imu_fill_max_ms = 1000.0;      // gaps longer than this are not filled (clock jump or bad stamp)
    bool drop_oldest = true;              // live: drop the oldest frame when the queue is full. Bag replay: false
    size_t frame_queue = 3;               // frames waiting for the worker when drop_oldest
    double image_ring_s = 2.0;            // images kept for depth requests
    bool clahe = false;                   // CLAHE(3.0, 8x8) before tracking, as the TUM-VI benchmark examples do.
                                          // The depth request keeps the raw image, like the depth cache
    bool collect_points = false;          // fill Result::points with the map points of the tracked frame
    double collect_map_s = 0.0;           // fill Result::map_points and keyframes every this many seconds of image
                                          // time, for display. 0: off
    std::string output_dir;               // where Stop() saves the trajectories. The node also chdirs there
};

struct Result
{
    double t = 0.0;
    int64_t stamp_ns = 0;
    int state = -1;                       // Tracking::eTrackingState: 2 OK, 3 RECENTLY_LOST
    bool imu_initialized = false;
    double time_from_imu_init = 0.0;      // System::GetTimeFromIMUInit: map time, the keyframe time since the first
                                          // keyframe of the map once the IMU is initialized (0 before). It is the
                                          // clock of the inertial refinements, see SettlingMapTime
    bool refined = false;                 // VIBA 2 has finished (System::InertialRefinementDone)
    bool map_changed = false;             // a loop closure or a map merge changed the map
    Sophus::SE3f Tcw;                     // left camera in the world, as Track* returns it
    Sophus::SE3f Twb;                     // body (IMU) in the world: Twc * Tbc^-1
    double track_ms = 0.0;
    std::vector<Eigen::Vector3f> points;  // world positions of the tracked map points (collect_points only)
    bool has_map = false;                 // map_points and keyframes are filled (collect_map_s only)
    std::vector<Eigen::Vector3f> map_points;                 // every point of the current map
    std::vector<std::pair<double, Sophus::SE3f> > keyframes; // stamp and Twb of its keyframes, in time order
};

// Scale, gravity, position and heading of the whole map can still move at once: VIBA 2 has not finished, or the map is
// younger than SettlingMapTime. A pose user (PX4 bridge, bench test) waits for the end of it.
inline bool Settling(bool imu_initialized, double time_from_imu_init, bool refined, bool stereo)
{
    return imu_initialized && (!refined || time_from_imu_init < SettlingMapTime(stereo));
}

struct Counters
{
    std::atomic<uint64_t> frames{0}, dropped_frames{0}, old_frames{0}, imu_rejected{0}, imu_wait_timeouts{0};
    std::atomic<uint64_t> imu_filled{0};  // samples added by the IMU gap fill
    std::atomic<uint64_t> imu_fill_skipped{0};  // gaps over imu_fill_max_ms, left unfilled
    std::atomic<uint64_t> imu_short_frames{0};  // frames not tracked: fewer than two IMU samples since the last one
    std::atomic<uint64_t> depth_requests{0}, depth_pushed{0}, depth_refused{0};
};

class NodeCore
{
public:
    using ResultCallback = std::function<void(const Result&)>;
    // t, stamp_ns, keyframe id, the keyframe image (left)
    using DepthRequestCallback = std::function<void(double, int64_t, unsigned long, const cv::Mat&)>;

    explicit NodeCore(const Options& o) : opt_(o) {}
    ~NodeCore() { Stop(); }

    // Builds the System (this can take seconds: the vocabulary is loaded) and starts the worker.
    // Returns an error message, empty on success.
    std::string Start(ResultCallback onResult, DepthRequestCallback onDepthRequest)
    {
        std::string err = CheckSettingsFile(opt_.settings);
        if(!err.empty())
            return err;
        if(!ReadTbc(opt_.settings, Tbc_))
            return "settings file " + opt_.settings + " has no 4x4 IMU.T_b_c1";
        onResult_ = onResult;
        onDepthRequest_ = onDepthRequest;
        system_.reset(new ORB_SLAM3::System(opt_.vocabulary, opt_.settings,
                                            opt_.stereo ? ORB_SLAM3::System::IMU_STEREO
                                                        : ORB_SLAM3::System::IMU_MONOCULAR,
                                            opt_.viewer));
        imageScale_ = system_->GetImageScale();
        // The keyframe callback runs in the worker (inside Track*), right after a keyframe is made.
        system_->SetKeyFrameCallback([this](double t, unsigned long id) { OnKeyFrame(t, id); });
        stop_ = false;
        worker_ = std::thread(&NodeCore::Run, this);
        return std::string();
    }

    void PushImu(int64_t stamp_ns, const Eigen::Vector3f& acc, const Eigen::Vector3f& gyr)
    {
        const double t = StampToSec(stamp_ns) + opt_.imu_time_offset_s;
        uint64_t filled = 0;
        {
            std::unique_lock<std::mutex> lock(mImu_);
            if(!(t > lastImuT_))
            {
                counters.imu_rejected++;
                return;
            }
            // Gap fill: stamps a + k * period, up to half a period before b (scripts/openloris_convert.py).
            const int64_t gapNs = (int64_t)std::llround(opt_.imu_fill_gap_ms * 1e6);
            const int64_t periodNs = (int64_t)std::llround(opt_.imu_fill_period_ms * 1e6);
            const int64_t maxNs = (int64_t)std::llround(opt_.imu_fill_max_ms * 1e6);
            const bool gap = gapNs > 0 && periodNs > 0 && haveLastImu_ && stamp_ns - lastImuNs_ > gapNs;
            if(gap && stamp_ns - lastImuNs_ > maxNs)
                counters.imu_fill_skipped++;   // so at most maxNs / periodNs samples are added under this lock
            else if(gap)
            {
                const int64_t a = lastImuNs_, b = stamp_ns;
                double prevT = lastImuT_;
                for(int64_t s = a + periodNs; s <= b - periodNs / 2; s += periodNs)
                {
                    const double ts = StampToSec(s) + opt_.imu_time_offset_s;
                    if(!(ts > prevT && ts < t))   // keep the stamps strictly increasing
                        continue;
                    const float w = (float)(double(s - a) / double(b - a));
                    const Eigen::Vector3f fa = lastAcc_ + w * (acc - lastAcc_);
                    const Eigen::Vector3f fg = lastGyr_ + w * (gyr - lastGyr_);
                    imu_.push_back(ORB_SLAM3::IMU::Point(fa.x(), fa.y(), fa.z(), fg.x(), fg.y(), fg.z(), ts));
                    prevT = ts;
                    filled++;
                }
            }
            imu_.push_back(ORB_SLAM3::IMU::Point(acc.x(), acc.y(), acc.z(), gyr.x(), gyr.y(), gyr.z(), t));
            lastImuT_ = t;
            lastImuNs_ = stamp_ns;
            lastAcc_ = acc;
            lastGyr_ = gyr;
            haveLastImu_ = true;
        }
        if(filled)
            counters.imu_filled += filled;
        cvImu_.notify_all();
    }

    void PushFrame(int64_t stamp_ns, const cv::Mat& left, const cv::Mat& right = cv::Mat())
    {
        {
            std::unique_lock<std::mutex> lock(mFrames_);
            if(opt_.drop_oldest && frames_.size() >= std::max<size_t>(1, opt_.frame_queue))
            {
                frames_.pop_front();
                counters.dropped_frames++;
            }
            frames_.push_back(Frame{stamp_ns, left, right});
        }
        cvFrames_.notify_one();
    }

    // Live depth for the keyframe image at stamp_ns. kind/full size/K/model as PriorNet::DepthView.
    bool PushDepth(int64_t stamp_ns, const cv::Mat& z, const ORB_SLAM3::PriorNet::DepthView& view)
    {
        if(!system_)
            return false;
        const bool ok = system_->InsertDepthMap(StampToSec(stamp_ns), z, view);
        if(ok) counters.depth_pushed++; else counters.depth_refused++;
        return ok;
    }

    // Services. They run between two frames in the worker.
    void RequestReset() { resetRequested_ = true; }
    void RequestResetActiveMap() { resetMapRequested_ = true; }
    void SetLocalizationMode(bool on) { localization_ = on ? 1 : 0; }

    // Stops the worker, shuts the System down (waits for local mapping and PriorNet) and saves the trajectories
    // f_<name>.txt and kf_<name>.txt in output_dir, the files the benchmark scores.
    void Stop(const std::string& name = "ucslam")
    {
        if(!system_ || stopped_)
            return;
        stop_ = true;
        cvFrames_.notify_all();
        cvImu_.notify_all();
        if(worker_.joinable())
            worker_.join();
        system_->Shutdown();
        const std::string dir = opt_.output_dir.empty() ? std::string(".") : opt_.output_dir;
        system_->SaveTrajectoryEuRoC(dir + "/f_" + name + ".txt");
        system_->SaveKeyFrameTrajectoryEuRoC(dir + "/kf_" + name + ".txt");
        stopped_ = true;
    }

    ORB_SLAM3::System* system() { return system_.get(); }
    const Sophus::SE3f& Tbc() const { return Tbc_; }
    Counters counters;

private:
    struct Frame { int64_t stamp_ns; cv::Mat left, right; };

    void OnKeyFrame(double t, unsigned long id)
    {
        if(!onDepthRequest_)
            return;
        cv::Mat img;
        int64_t ns = 0;
        {
            std::unique_lock<std::mutex> lock(mRing_);
            // The keyframe stamp is the image stamp passed to Track*, so the ring holds it exactly.
            for(std::deque<std::pair<int64_t, cv::Mat> >::const_reverse_iterator it = ring_.rbegin(); it != ring_.rend(); ++it)
                if(std::llabs(it->first - (int64_t)std::llround(t * 1e9)) <= 1000)   // 1 us: the same image
                {
                    img = it->second;
                    ns = it->first;
                    break;
                }
        }
        if(img.empty())
            return;
        counters.depth_requests++;
        onDepthRequest_(t, ns, id, img);
    }

    void Run()
    {
        double lastT = -1.0;
        bool tracked = false;   // a frame was passed to Track*: the next one needs IMU samples since then
        bool refinedLast = false;   // the base system marks VIBA 2 a moment before it starts, so two frames must agree
        while(!stop_)
        {
            Frame f;
            {
                std::unique_lock<std::mutex> lock(mFrames_);
                cvFrames_.wait_for(lock, std::chrono::milliseconds(50), [this] { return stop_ || !frames_.empty(); });
                if(stop_)
                    break;
                if(frames_.empty())
                    continue;
                f = frames_.front();
                frames_.pop_front();
            }
            const double t = StampToSec(f.stamp_ns);
            if(!(t > lastT))
            {
                counters.old_frames++;
                continue;
            }
            HandleServices();

            // IMU up to the image stamp
            std::vector<ORB_SLAM3::IMU::Point> vImu;
            {
                std::unique_lock<std::mutex> lock(mImu_);
                const bool got = cvImu_.wait_for(lock, std::chrono::microseconds((long long)(opt_.imu_wait_ms * 1000.0)),
                                                 [this, t] { return stop_ || (!imu_.empty() && imu_.back().t >= t); });
                if(!got)
                    counters.imu_wait_timeouts++;
                while(!imu_.empty() && imu_.front().t <= t)
                {
                    vImu.push_back(imu_.front());
                    imu_.pop_front();
                }
            }
            if(stop_)
                break;
            // A frame interval with fewer than two IMU samples makes the base system skip the preintegration of
            // the frame and crash later (docs/protocol.md, the check of the offline converter). This happens when
            // the IMU stops for longer than imu_wait_ms. Such a frame is not tracked. Its samples go back to the
            // queue, so the next frame integrates over both intervals, as after a dropped frame.
            if(tracked && vImu.size() < 2)
            {
                {
                    std::unique_lock<std::mutex> lock(mImu_);
                    for(std::vector<ORB_SLAM3::IMU::Point>::reverse_iterator it = vImu.rbegin(); it != vImu.rend(); ++it)
                        imu_.push_front(*it);
                }
                counters.imu_short_frames++;
                continue;
            }
            if(onDepthRequest_)   // no ring without depth requests (depth off)
            {
                std::unique_lock<std::mutex> lock(mRing_);
                ring_.push_back(std::make_pair(f.stamp_ns, f.left));
                while(!ring_.empty() && StampToSec(f.stamp_ns - ring_.front().first) > opt_.image_ring_s)
                    ring_.pop_front();
            }

            // The steps of the benchmark examples before Track*: CLAHE (TUM-VI examples), then the resize by
            // GetImageScale. With File.version 1.0 settings that scale is 1 and Track* itself resizes to
            // Camera.newWidth x newHeight. The ring above keeps the raw image.
            cv::Mat left = f.left, right = f.right;
            if(opt_.clahe)
            {
                left = left.clone();
                clahe_->apply(left, left);
                if(!right.empty())
                {
                    right = right.clone();
                    clahe_->apply(right, right);
                }
            }
            if(imageScale_ != 1.f)
            {
                cv::resize(left, left, cv::Size(int(left.cols * imageScale_), int(left.rows * imageScale_)));
                if(!right.empty())
                    cv::resize(right, right, cv::Size(int(right.cols * imageScale_), int(right.rows * imageScale_)));
            }

            const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            Result r;
            r.Tcw = opt_.stereo ? system_->TrackStereo(left, right, t, vImu)
                                : system_->TrackMonocular(left, t, vImu);
            r.track_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            r.t = t;
            r.stamp_ns = f.stamp_ns;
            r.state = system_->GetTrackingState();
            r.time_from_imu_init = system_->GetTimeFromIMUInit();
            r.imu_initialized = r.time_from_imu_init > 0.0;
            const bool refinedNow = system_->InertialRefinementDone();
            r.refined = refinedNow && refinedLast;
            refinedLast = refinedNow;
            r.map_changed = system_->MapChanged();
            r.Twb = r.Tcw.inverse() * Tbc_.inverse();
            const bool mapDue = opt_.collect_map_s > 0.0 && r.imu_initialized && std::fabs(t - lastMapT_) >= opt_.collect_map_s;
            if(opt_.collect_points || mapDue)
            {
                const std::vector<ORB_SLAM3::MapPoint*> vMP = system_->GetTrackedMapPoints();
                ORB_SLAM3::Map* map = NULL;
                for(size_t i = 0; i < vMP.size(); i++)
                    if(vMP[i] && !vMP[i]->isBad())
                    {
                        map = vMP[i]->GetMap();
                        if(opt_.collect_points)
                            r.points.push_back(vMP[i]->GetWorldPos());
                    }
                if(mapDue && map)
                {
                    CollectMap(map, r);
                    lastMapT_ = t;
                }
            }
            counters.frames++;
            lastT = t;
            tracked = true;
            if(onResult_)
                onResult_(r);
        }
    }

    // The map of the tracked points, read between two frames. The base system never frees map points or keyframes.
    static void CollectMap(ORB_SLAM3::Map* map, Result& r)
    {
        const std::vector<ORB_SLAM3::MapPoint*> vMP = map->GetAllMapPoints();
        r.map_points.reserve(vMP.size());
        for(size_t i = 0; i < vMP.size(); i++)
            if(vMP[i] && !vMP[i]->isBad())
                r.map_points.push_back(vMP[i]->GetWorldPos());
        const std::vector<ORB_SLAM3::KeyFrame*> vKF = map->GetAllKeyFrames();
        r.keyframes.reserve(vKF.size());
        for(size_t i = 0; i < vKF.size(); i++)
            if(vKF[i] && !vKF[i]->isBad())
                r.keyframes.push_back(std::make_pair(vKF[i]->mTimeStamp, vKF[i]->GetImuPose()));
        std::sort(r.keyframes.begin(), r.keyframes.end(),
                  [](const std::pair<double, Sophus::SE3f>& a, const std::pair<double, Sophus::SE3f>& b)
                  { return a.first < b.first; });
        r.has_map = true;
    }

    void HandleServices()
    {
        if(resetRequested_.exchange(false))
            system_->Reset();
        if(resetMapRequested_.exchange(false))
            system_->ResetActiveMap();
        const int loc = localization_.exchange(-1);
        if(loc == 1) system_->ActivateLocalizationMode();
        if(loc == 0) system_->DeactivateLocalizationMode();
    }

    Options opt_;
    std::unique_ptr<ORB_SLAM3::System> system_;
    float imageScale_ = 1.f;
    cv::Ptr<cv::CLAHE> clahe_ = cv::createCLAHE(3.0, cv::Size(8, 8));
    Sophus::SE3f Tbc_;
    ResultCallback onResult_;
    DepthRequestCallback onDepthRequest_;
    std::thread worker_;
    double lastMapT_ = -1e300;            // image stamp of the last CollectMap, worker only
    std::atomic<bool> stop_{false};
    bool stopped_ = false;
    std::atomic<bool> resetRequested_{false}, resetMapRequested_{false};
    std::atomic<int> localization_{-1};

    std::mutex mImu_;
    std::condition_variable cvImu_;
    std::deque<ORB_SLAM3::IMU::Point> imu_;
    double lastImuT_ = -1e300;            // stamp of the last accepted IMU sample
    int64_t lastImuNs_ = 0;               // the same sample for the gap fill: message stamp and values
    Eigen::Vector3f lastAcc_ = Eigen::Vector3f::Zero(), lastGyr_ = Eigen::Vector3f::Zero();
    bool haveLastImu_ = false;

    std::mutex mFrames_;
    std::condition_variable cvFrames_;
    std::deque<Frame> frames_;

    std::mutex mRing_;
    std::deque<std::pair<int64_t, cv::Mat> > ring_;
};

}  // namespace ucslam_node

#endif  // UCSLAM_NODE_CORE_H
