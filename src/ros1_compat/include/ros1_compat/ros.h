// ros1_compat: run ROS 1 (roscpp-style) node code on ROS 2 Jazzy, for the aeromaze EGO-Planner-V2
// port on pi1-swarm. Header-only.
//
// Design: rclcpp receives messages and timer ticks on a background executor thread and only
// QUEUES them. ros::spin() / ros::spinOnce() run the queued callbacks on the calling thread, one at
// a time, exactly like a roscpp CallbackQueue. So:
//   * the planner stays single-threaded (no new data races), and
//   * a callback may call ros::spinOnce() itself (EGOReplanFSM::planFromGlobalTraj waits for the
//     exec timer that way), which an rclcpp executor cannot do.
// Per-subscription queue_size is honoured like roscpp: the oldest pending message is dropped.
//
// Name mapping:  private NodeHandle("~") topic "planning/trajectory" -> "~/planning/trajectory"
//                param "grid_map/resolution" -> "grid_map.resolution"
#ifndef ROS1_COMPAT_ROS_H
#define ROS1_COMPAT_ROS_H

#ifndef BOOST_BIND_GLOBAL_PLACEHOLDERS
#define BOOST_BIND_GLOBAL_PLACEHOLDERS
#endif
#include <boost/bind.hpp>
#include <boost/shared_ptr.hpp>

#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ostream>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace ros
{
class Duration
{
public:
    double sec{0.0};
    Duration() = default;
    explicit Duration(double s) : sec(s) {}
    Duration(int32_t s, int32_t ns) : sec(s + ns * 1e-9) {}
    Duration(const builtin_interfaces::msg::Duration &d) : sec(d.sec + d.nanosec * 1e-9) {}
    operator builtin_interfaces::msg::Duration() const
    {
        builtin_interfaces::msg::Duration d;
        int64_t ns = static_cast<int64_t>(sec * 1e9);
        d.sec = static_cast<int32_t>(ns / 1000000000LL);
        d.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
        return d;
    }
    double toSec() const { return sec; }
    int64_t toNSec() const { return static_cast<int64_t>(sec * 1e9); }
    bool isZero() const { return sec == 0.0; }
    bool sleep() const
    {
        if (sec > 0) std::this_thread::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(sec * 1e9)));
        return true;
    }
    Duration operator+(const Duration &o) const { return Duration(sec + o.sec); }
    Duration operator-(const Duration &o) const { return Duration(sec - o.sec); }
    Duration operator-() const { return Duration(-sec); }
    Duration operator*(double s) const { return Duration(sec * s); }
    Duration &operator+=(const Duration &o) { sec += o.sec; return *this; }
    Duration &operator-=(const Duration &o) { sec -= o.sec; return *this; }
    bool operator<(const Duration &o) const { return sec < o.sec; }
    bool operator>(const Duration &o) const { return sec > o.sec; }
    bool operator<=(const Duration &o) const { return sec <= o.sec; }
    bool operator>=(const Duration &o) const { return sec >= o.sec; }
    bool operator==(const Duration &o) const { return sec == o.sec; }
    bool operator!=(const Duration &o) const { return sec != o.sec; }
};
typedef Duration WallDuration;

namespace compat
{
inline rclcpp::Clock &clock()
{
    static rclcpp::Clock c(RCL_ROS_TIME);
    return c;
}
} // namespace compat

class Time
{
public:
    int64_t ns{0};
    Time() = default;
    explicit Time(double s) : ns(static_cast<int64_t>(s * 1e9)) {}
    explicit Time(int s) : ns(static_cast<int64_t>(s) * 1000000000LL) {}
    Time(uint32_t s, uint32_t n) : ns(static_cast<int64_t>(s) * 1000000000LL + n) {}
    Time(const builtin_interfaces::msg::Time &t) : ns(static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec) {}
    operator builtin_interfaces::msg::Time() const
    {
        builtin_interfaces::msg::Time t;
        t.sec = static_cast<int32_t>(ns / 1000000000LL);
        t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
        return t;
    }
    static Time now()
    {
        Time t;
        t.ns = compat::clock().now().nanoseconds();
        return t;
    }
    Time &fromSec(double s) { ns = static_cast<int64_t>(s * 1e9); return *this; }
    double toSec() const { return static_cast<double>(ns) * 1e-9; }
    int64_t toNSec() const { return ns; }
    bool isZero() const { return ns == 0; }
    Duration operator-(const Time &o) const { return Duration(static_cast<double>(ns - o.ns) * 1e-9); }
    Time operator+(const Duration &d) const { Time t; t.ns = ns + d.toNSec(); return t; }
    Time operator-(const Duration &d) const { Time t; t.ns = ns - d.toNSec(); return t; }
    Time &operator+=(const Duration &d) { ns += d.toNSec(); return *this; }
    Time &operator-=(const Duration &d) { ns -= d.toNSec(); return *this; }
    bool operator<(const Time &o) const { return ns < o.ns; }
    bool operator>(const Time &o) const { return ns > o.ns; }
    bool operator<=(const Time &o) const { return ns <= o.ns; }
    bool operator>=(const Time &o) const { return ns >= o.ns; }
    bool operator==(const Time &o) const { return ns == o.ns; }
    bool operator!=(const Time &o) const { return ns != o.ns; }
};
typedef Time WallTime;

// roscpp prints times as sec.nsec
inline std::ostream &operator<<(std::ostream &o, const Time &t)
{
    char b[40];
    std::snprintf(b, sizeof(b), "%lld.%09lld", static_cast<long long>(t.ns / 1000000000LL),
                  static_cast<long long>(t.ns % 1000000000LL));
    return o << b;
}
inline std::ostream &operator<<(std::ostream &o, const Duration &d) { return o << d.sec; }

struct TimerEvent
{
    Time current_real, current_expected, last_real, last_expected;
};

class TransportHints
{
public:
    bool reliable_{true};
    TransportHints &tcpNoDelay(bool = true) { return *this; }
    TransportHints &tcp() { return *this; }
    TransportHints &udp() { reliable_ = false; return *this; }
    TransportHints &unreliable() { reliable_ = false; return *this; }
    TransportHints &reliable() { reliable_ = true; return *this; }
};
typedef std::shared_ptr<void const> VoidConstPtr;

namespace init_options
{
enum InitOption { NoSigintHandler = 1, AnonymousName = 2, NoRosout = 4 };
}

// ------------------------------------------------------------------ core: node + callback queue
namespace compat
{
struct Task
{
    std::function<void()> fn;
    std::shared_ptr<std::atomic<bool>> cancelled; // set when a newer message pushed this one out
};

struct Core
{
    rclcpp::Node::SharedPtr node;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    std::thread exec_thread;
    std::mutex mtx;
    std::condition_variable cv;
    std::deque<Task> queue;
    bool started{false};

    void push(Task t)
    {
        {
            std::lock_guard<std::mutex> lk(mtx);
            queue.push_back(std::move(t));
        }
        cv.notify_one();
    }
    bool pop(Task &t, std::chrono::milliseconds wait)
    {
        std::unique_lock<std::mutex> lk(mtx);
        if (queue.empty() && wait.count() > 0) cv.wait_for(lk, wait);
        if (queue.empty()) return false;
        t = std::move(queue.front());
        queue.pop_front();
        return true;
    }
    size_t size()
    {
        std::lock_guard<std::mutex> lk(mtx);
        return queue.size();
    }
};

inline Core &core()
{
    static Core c;
    return c;
}

inline rclcpp::Logger logger()
{
    return core().node ? core().node->get_logger() : rclcpp::get_logger("ros1_compat");
}

inline void run(Task &t)
{
    if (t.cancelled && t.cancelled->load()) return;
    t.fn();
}

// Per-subscription bounded pending list, like a roscpp subscription queue.
struct SubQueue
{
    std::mutex mtx;
    std::deque<std::shared_ptr<std::atomic<bool>>> pending;
    size_t limit{1};
    std::shared_ptr<std::atomic<bool>> add()
    {
        auto flag = std::make_shared<std::atomic<bool>>(false);
        std::lock_guard<std::mutex> lk(mtx);
        // forget entries that already ran
        while (!pending.empty() && pending.front().use_count() == 1) pending.pop_front();
        while (pending.size() >= limit && !pending.empty())
        {
            pending.front()->store(true);
            pending.pop_front();
        }
        pending.push_back(flag);
        return flag;
    }
};

// Callback parameter P -> message type, and how to call it from a shared_ptr<const M>.
template <class P, class = void>
struct MsgOf
{
    using type = std::remove_cv_t<std::remove_reference_t<P>>;
};
template <class P>
struct MsgOf<P, std::void_t<typename std::decay_t<P>::element_type>>
{
    using type = std::remove_const_t<typename std::decay_t<P>::element_type>;
};

template <class P, class M>
decltype(auto) adapt(const std::shared_ptr<const M> &m)
{
    using D = std::decay_t<P>;
    if constexpr (std::is_same<D, std::shared_ptr<M>>::value)
        return std::const_pointer_cast<M>(m);
    else if constexpr (std::is_same<D, boost::shared_ptr<M>>::value || std::is_same<D, boost::shared_ptr<const M>>::value)
    {
        auto keep = m;
        return D(const_cast<M *>(keep.get()), [keep](M *) {});
    }
    else if constexpr (std::is_same<D, std::shared_ptr<const M>>::value)
        return m;
    else
        return static_cast<const M &>(*m);
}

inline std::string param_name(const std::string &name)
{
    std::string n = name;
    if (!n.empty() && n[0] == '~') n.erase(0, 1);
    while (!n.empty() && n[0] == '/') n.erase(0, 1);
    for (auto &c : n)
        if (c == '/') c = '.';
    return n;
}

template <class T>
bool param_as(const rclcpp::Parameter &p, T &out)
{
    using rclcpp::ParameterType;
    const auto t = p.get_type();
    if (t == ParameterType::PARAMETER_NOT_SET) return false;
    if constexpr (std::is_same<T, bool>::value)
    {
        if (t == ParameterType::PARAMETER_BOOL) { out = p.as_bool(); return true; }
        if (t == ParameterType::PARAMETER_INTEGER) { out = p.as_int() != 0; return true; }
    }
    else if constexpr (std::is_integral<T>::value)
    {
        if (t == ParameterType::PARAMETER_INTEGER) { out = static_cast<T>(p.as_int()); return true; }
        if (t == ParameterType::PARAMETER_DOUBLE) { out = static_cast<T>(p.as_double()); return true; }
        if (t == ParameterType::PARAMETER_BOOL) { out = static_cast<T>(p.as_bool()); return true; }
    }
    else if constexpr (std::is_floating_point<T>::value)
    {
        if (t == ParameterType::PARAMETER_DOUBLE) { out = static_cast<T>(p.as_double()); return true; }
        if (t == ParameterType::PARAMETER_INTEGER) { out = static_cast<T>(p.as_int()); return true; }
    }
    else if constexpr (std::is_same<T, std::string>::value)
    {
        if (t == ParameterType::PARAMETER_STRING) { out = p.as_string(); return true; }
    }
    else if constexpr (std::is_same<T, std::vector<double>>::value)
    {
        if (t == ParameterType::PARAMETER_DOUBLE_ARRAY) { out = p.as_double_array(); return true; }
        if (t == ParameterType::PARAMETER_INTEGER_ARRAY)
        {
            out.clear();
            for (auto v : p.as_integer_array()) out.push_back(static_cast<double>(v));
            return true;
        }
    }
    else if constexpr (std::is_same<T, std::vector<int>>::value)
    {
        if (t == ParameterType::PARAMETER_INTEGER_ARRAY)
        {
            out.clear();
            for (auto v : p.as_integer_array()) out.push_back(static_cast<int>(v));
            return true;
        }
    }
    else if constexpr (std::is_same<T, std::vector<std::string>>::value)
    {
        if (t == ParameterType::PARAMETER_STRING_ARRAY) { out = p.as_string_array(); return true; }
    }
    RCLCPP_ERROR(logger(), "param %s has an unexpected type (%s)", p.get_name().c_str(), p.get_type_name().c_str());
    return false;
}

template <class T>
rclcpp::ParameterValue to_value(const T &v)
{
    if constexpr (std::is_same<T, bool>::value) return rclcpp::ParameterValue(v);
    else if constexpr (std::is_integral<T>::value) return rclcpp::ParameterValue(static_cast<int64_t>(v));
    else if constexpr (std::is_floating_point<T>::value) return rclcpp::ParameterValue(static_cast<double>(v));
    else if constexpr (std::is_same<T, std::vector<int>>::value)
        return rclcpp::ParameterValue(std::vector<int64_t>(v.begin(), v.end()));
    else return rclcpp::ParameterValue(v);
}
} // namespace compat

// ------------------------------------------------------------------ handles
class Publisher
{
public:
    std::shared_ptr<rclcpp::PublisherBase> pub_;
    std::function<void(const void *)> publish_fn_;
    template <class M>
    void publish(const M &msg) const
    {
        if (pub_) std::static_pointer_cast<rclcpp::Publisher<M>>(pub_)->publish(msg);
    }
    template <class M>
    void publish(const std::shared_ptr<M> &msg) const { if (msg) publish(*msg); }
    template <class M>
    void publish(const boost::shared_ptr<M> &msg) const { if (msg) publish(*msg); }
    uint32_t getNumSubscribers() const { return pub_ ? static_cast<uint32_t>(pub_->get_subscription_count() + pub_->get_intra_process_subscription_count()) : 0; }
    std::string getTopic() const { return pub_ ? pub_->get_topic_name() : ""; }
    void shutdown() { pub_.reset(); }
    explicit operator bool() const { return static_cast<bool>(pub_); }
};

class Subscriber
{
public:
    std::shared_ptr<rclcpp::SubscriptionBase> sub_;
    std::string getTopic() const { return sub_ ? sub_->get_topic_name() : ""; }
    uint32_t getNumPublishers() const { return sub_ ? static_cast<uint32_t>(sub_->get_publisher_count()) : 0; }
    void shutdown() { sub_.reset(); }
    explicit operator bool() const { return static_cast<bool>(sub_); }
};

class Timer
{
public:
    rclcpp::TimerBase::SharedPtr timer_;
    void stop() { if (timer_) timer_->cancel(); }
    void start() { if (timer_) timer_->reset(); }
    bool hasStarted() const { return timer_ && !timer_->is_canceled(); }
    explicit operator bool() const { return static_cast<bool>(timer_); }
};

inline bool ok() { return rclcpp::ok(); }
inline bool isShuttingDown() { return !rclcpp::ok(); }
inline bool isStarted() { return compat::core().started; }
inline bool isInitialized() { return compat::core().started; }
inline void shutdown() { rclcpp::shutdown(); }

inline void init(int &argc, char **argv, const std::string &name, uint32_t = 0)
{
    auto &c = compat::core();
    if (c.started) return;
    rclcpp::init(argc, argv);
    c.node = std::make_shared<rclcpp::Node>(name);
    c.exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    c.exec->add_node(c.node);
    c.exec_thread = std::thread([&c]() {
        c.exec->spin();
    });
    c.exec_thread.detach();
    c.started = true;
}

// Run every callback that was queued when called (roscpp spinOnce semantics). Re-entrant.
inline void spinOnce()
{
    auto &c = compat::core();
    size_t n = c.size();
    compat::Task t;
    while (n-- > 0 && c.pop(t, std::chrono::milliseconds(0))) compat::run(t);
}

inline void spin()
{
    auto &c = compat::core();
    compat::Task t;
    while (rclcpp::ok())
        if (c.pop(t, std::chrono::milliseconds(100))) compat::run(t);
}
inline void waitForShutdown()
{
    while (rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

class Rate
{
public:
    explicit Rate(double hz) : period_(1.0 / hz), next_(std::chrono::steady_clock::now()) {}
    bool sleep()
    {
        next_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(period_));
        auto now = std::chrono::steady_clock::now();
        if (next_ < now) { next_ = now; return false; }
        std::this_thread::sleep_until(next_);
        return true;
    }
private:
    double period_;
    std::chrono::steady_clock::time_point next_;
};
typedef Rate WallRate;

class NodeHandle
{
public:
    NodeHandle(const std::string &ns = std::string()) : private_(!ns.empty() && ns[0] == '~') {}
    NodeHandle(const NodeHandle &, const std::string &ns) : private_(!ns.empty() && ns[0] == '~') {}

    rclcpp::Node::SharedPtr node() const { return compat::core().node; }

    std::string resolveName(const std::string &name) const
    {
        if (name.empty() || name[0] == '/') return name;
        if (name[0] == '~') return name.size() > 1 && name[1] == '/' ? name : "~/" + name.substr(1);
        return private_ ? "~/" + name : name;
    }

    // ---- params
    template <class T>
    bool getParam(const std::string &name, T &out) const
    {
        auto n = node();
        const std::string pn = compat::param_name(name);
        if (!n->has_parameter(pn))
        {
            rcl_interfaces::msg::ParameterDescriptor d;
            d.dynamic_typing = true;
            n->declare_parameter(pn, rclcpp::ParameterValue(), d);
        }
        rclcpp::Parameter p;
        if (!n->get_parameter(pn, p)) return false;
        return compat::param_as(p, out);
    }
    bool hasParam(const std::string &name) const
    {
        rclcpp::Parameter p;
        auto n = node();
        const std::string pn = compat::param_name(name);
        return n->has_parameter(pn) ? (n->get_parameter(pn, p) && p.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET)
                                    : n->get_node_parameters_interface()->get_parameter_overrides().count(pn) > 0;
    }
    template <class T, class D>
    bool param(const std::string &name, T &out, const D &def) const
    {
        auto n = node();
        const std::string pn = compat::param_name(name);
        if (!n->has_parameter(pn))
        {
            rcl_interfaces::msg::ParameterDescriptor d;
            d.dynamic_typing = true;
            n->declare_parameter(pn, compat::to_value(static_cast<T>(def)), d);
        }
        rclcpp::Parameter p;
        if (n->get_parameter(pn, p) && compat::param_as(p, out)) return true;
        out = static_cast<T>(def);
        return false;
    }
    template <class T>
    T param(const std::string &name, const T &def) const
    {
        T v;
        param(name, v, def);
        return v;
    }
    std::string param(const std::string &name, const char *def) const { return param<std::string>(name, std::string(def)); }

    // ---- publishers
    template <class M>
    Publisher advertise(const std::string &topic, uint32_t queue_size, bool latch = false) const
    {
        rclcpp::QoS q(queue_size ? queue_size : 1);
        q.reliable();
        if (latch) q.transient_local();
        Publisher p;
        p.pub_ = node()->create_publisher<M>(resolveName(topic), q);
        return p;
    }

    // ---- subscribers (callback runs from the compat queue, see top of file)
    template <class M, class F>
    Subscriber subscribe_impl(const std::string &topic, uint32_t queue_size, F &&f, const TransportHints &th) const
    {
        auto sq = std::make_shared<compat::SubQueue>();
        sq->limit = queue_size ? queue_size : 1;
        rclcpp::QoS q(queue_size ? queue_size : 1);
        // mavros publishes best-effort; a reliable subscriber would never match it.
        const std::string rt = resolveName(topic);
        if (!th.reliable_ || rt.rfind("/mavros", 0) == 0) q.best_effort(); else q.reliable();
        auto fn = std::make_shared<std::decay_t<F>>(std::forward<F>(f));
        Subscriber s;
        s.sub_ = node()->create_subscription<M>(rt, q, [sq, fn](std::shared_ptr<const M> m) {
            compat::Task t;
            t.cancelled = sq->add();
            t.fn = [fn, m]() { (*fn)(m); };
            compat::core().push(std::move(t));
        });
        return s;
    }

    // member function, message type deduced: nh.subscribe("odom", 1, &C::cb, this)
    template <class P, class T>
    Subscriber subscribe(const std::string &topic, uint32_t q, void (T::*fp)(P), T *obj,
                         const TransportHints &th = TransportHints()) const
    {
        using M = typename compat::MsgOf<P>::type;
        return subscribe_impl<M>(topic, q, [fp, obj](const std::shared_ptr<const M> &m) { (obj->*fp)(compat::adapt<P, M>(m)); }, th);
    }
    // member function, explicit message type: nh.subscribe<M>("odom", 1, &C::cb, this)
    template <class M, class P, class T>
    Subscriber subscribe(const std::string &topic, uint32_t q, void (T::*fp)(P), T *obj,
                         const TransportHints &th = TransportHints()) const
    {
        static_assert(std::is_same<typename compat::MsgOf<P>::type, M>::value, "callback type != M");
        return subscribe<P, T>(topic, q, fp, obj, th);
    }
    // free function, deduced
    template <class P>
    Subscriber subscribe(const std::string &topic, uint32_t q, void (*fp)(P),
                         const TransportHints &th = TransportHints()) const
    {
        using M = typename compat::MsgOf<P>::type;
        return subscribe_impl<M>(topic, q, [fp](const std::shared_ptr<const M> &m) { fp(compat::adapt<P, M>(m)); }, th);
    }
    // functor (boost::bind / lambda), explicit message type: nh.subscribe<M>(t, q, boost::bind(...), VoidConstPtr(), hints)
    template <class M, class F,
              class = std::enable_if_t<!std::is_member_function_pointer<std::decay_t<F>>::value && !std::is_pointer<std::decay_t<F>>::value>>
    Subscriber subscribe(const std::string &topic, uint32_t q, F f, const VoidConstPtr & = VoidConstPtr(),
                         const TransportHints &th = TransportHints()) const
    {
        return subscribe_impl<M>(topic, q, [f](const std::shared_ptr<const M> &m) mutable { f(m); }, th);
    }

    // ---- timers (ROS time, ticks go through the compat queue; a tick still pending is not re-queued)
    template <class F>
    Timer createTimer_impl(const Duration &period, F &&f, bool oneshot) const
    {
        auto pending = std::make_shared<std::atomic<bool>>(false);
        auto fn = std::make_shared<std::decay_t<F>>(std::forward<F>(f));
        auto last = std::make_shared<Time>(Time::now());
        Timer t;
        auto holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
        t.timer_ = node()->create_timer(std::chrono::nanoseconds(period.toNSec()), [fn, pending, last, oneshot, holder]() {
            if (oneshot && *holder) (*holder)->cancel();
            if (pending->exchange(true)) return;
            compat::Task task;
            task.fn = [fn, pending, last]() {
                pending->store(false);
                TimerEvent e;
                e.current_real = e.current_expected = Time::now();
                e.last_real = e.last_expected = *last;
                *last = e.current_real;
                (*fn)(e);
            };
            compat::core().push(std::move(task));
        });
        *holder = t.timer_;
        return t;
    }
    template <class T>
    Timer createTimer(const Duration &period, void (T::*fp)(const TimerEvent &), T *obj, bool oneshot = false, bool = true) const
    {
        return createTimer_impl(period, [fp, obj](const TimerEvent &e) { (obj->*fp)(e); }, oneshot);
    }
    Timer createTimer(const Duration &period, void (*fp)(const TimerEvent &), bool oneshot = false, bool = true) const
    {
        return createTimer_impl(period, [fp](const TimerEvent &e) { fp(e); }, oneshot);
    }
    template <class F, class = std::enable_if_t<!std::is_member_function_pointer<std::decay_t<F>>::value>>
    Timer createTimer(const Duration &period, F f, bool oneshot = false, bool = true) const
    {
        return createTimer_impl(period, [f](const TimerEvent &e) mutable { f(e); }, oneshot);
    }

private:
    bool private_{false};
};
} // namespace ros

// ------------------------------------------------------------------ logging
#define ROS1C_LOGGER ros::compat::logger()
#define ROS1C_CLOCK ros::compat::clock()
#define ROS_DEBUG(...) RCLCPP_DEBUG(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_INFO(...) RCLCPP_INFO(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_FATAL(...) RCLCPP_FATAL(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_DEBUG_STREAM(x) RCLCPP_DEBUG_STREAM(ROS1C_LOGGER, x)
#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(ROS1C_LOGGER, x)
#define ROS_WARN_STREAM(x) RCLCPP_WARN_STREAM(ROS1C_LOGGER, x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(ROS1C_LOGGER, x)
#define ROS_FATAL_STREAM(x) RCLCPP_FATAL_STREAM(ROS1C_LOGGER, x)
#define ROS1C_MS(p) static_cast<int>((p) * 1000)
#define ROS_DEBUG_THROTTLE(p, ...) RCLCPP_DEBUG_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), __VA_ARGS__)
#define ROS_INFO_THROTTLE(p, ...) RCLCPP_INFO_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), __VA_ARGS__)
#define ROS_WARN_THROTTLE(p, ...) RCLCPP_WARN_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(p, ...) RCLCPP_ERROR_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), __VA_ARGS__)
#define ROS_INFO_STREAM_THROTTLE(p, x) RCLCPP_INFO_STREAM_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), x)
#define ROS_WARN_STREAM_THROTTLE(p, x) RCLCPP_WARN_STREAM_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), x)
#define ROS_ERROR_STREAM_THROTTLE(p, x) RCLCPP_ERROR_STREAM_THROTTLE(ROS1C_LOGGER, ROS1C_CLOCK, ROS1C_MS(p), x)
#define ROS_INFO_ONCE(...) RCLCPP_INFO_ONCE(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_WARN_ONCE(...) RCLCPP_WARN_ONCE(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_ERROR_ONCE(...) RCLCPP_ERROR_ONCE(ROS1C_LOGGER, __VA_ARGS__)
#define ROS_DEBUG_COND(c, ...) RCLCPP_DEBUG_EXPRESSION(ROS1C_LOGGER, c, __VA_ARGS__)
#define ROS_INFO_COND(c, ...) RCLCPP_INFO_EXPRESSION(ROS1C_LOGGER, c, __VA_ARGS__)
#define ROS_WARN_COND(c, ...) RCLCPP_WARN_EXPRESSION(ROS1C_LOGGER, c, __VA_ARGS__)
#define ROS_ERROR_COND(c, ...) RCLCPP_ERROR_EXPRESSION(ROS1C_LOGGER, c, __VA_ARGS__)
#define ROS_BREAK() std::abort()
#define ROS_ASSERT(cond) do { if (!(cond)) { RCLCPP_FATAL(ROS1C_LOGGER, "ASSERTION FAILED: %s", #cond); std::abort(); } } while (0)
#define ROS_ASSERT_MSG(cond, ...) do { if (!(cond)) { RCLCPP_FATAL(ROS1C_LOGGER, __VA_ARGS__); std::abort(); } } while (0)

#endif
