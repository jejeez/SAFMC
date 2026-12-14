#ifndef RELOC_LOG_H
#define RELOC_LOG_H
// Relocalization event log: one JSON object per line (JSON Lines), written to
// FAST_LIO/Log/reloc_<date>_<time>.jsonl with Log/reloc_latest.jsonl pointing at
// the newest. Every record has "w" (wall seconds since the log opened), "t"
// (lidar time in s, -1 when not tied to a scan) and "ev" (event name).
// Each record is flushed as it is written, so a crash still leaves a complete
// log. Thread-safe: the IMU spinner thread logs HF-odometry events.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <mutex>
#include <string>
#include <unistd.h>

// Builds the fields of one record:  RelocFields().num("fit", f).integer("n", 3)
class RelocFields
{
public:
    RelocFields &num(const char *k, double v)
    {
        key(k);
        if (!std::isfinite(v)) { s_ += "null"; return *this; }
        char b[32];
        snprintf(b, sizeof(b), "%.6g", v);
        s_ += b;
        return *this;
    }
    RelocFields &integer(const char *k, long v) { key(k); s_ += std::to_string(v); return *this; }
    RelocFields &boolean(const char *k, bool v) { key(k); s_ += v ? "true" : "false"; return *this; }
    RelocFields &str(const char *k, const std::string &v)
    {
        key(k);
        s_ += '"';
        for (char c : v)
        {
            if (c == '"' || c == '\\') s_ += '\\';
            s_ += (c == '\n' ? ' ' : c);
        }
        s_ += '"';
        return *this;
    }
    // Already-serialized JSON (a nested object or an array).
    RelocFields &raw(const char *k, const std::string &json) { key(k); s_ += json; return *this; }
    // These fields as a standalone JSON object, for nesting via raw().
    std::string object() const { return "{" + (s_.empty() ? std::string() : s_.substr(1)) + "}"; }
    const std::string &body() const { return s_; }

private:
    void key(const char *k) { s_ += ",\""; s_ += k; s_ += "\":"; }
    std::string s_;
};

class RelocLog
{
public:
    bool open(const std::string &dir)
    {
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
        const std::string name = std::string("reloc_") + stamp + ".jsonl";
        std::lock_guard<std::mutex> lk(mtx_);
        out_.open(dir + name, std::ios::out | std::ios::trunc);
        if (!out_.is_open()) return false;
        path_ = dir + name;
        const std::string latest = dir + "reloc_latest.jsonl";
        unlink(latest.c_str());
        if (symlink(name.c_str(), latest.c_str()) != 0) { /* best effort */ }
        t0_ = std::chrono::steady_clock::now();
        return true;
    }
    bool is_open() const { return out_.is_open(); }
    const std::string &path() const { return path_; }

    void event(const char *ev, double t_lidar, const RelocFields &f = RelocFields())
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!out_.is_open()) return;
        char head[96];
        snprintf(head, sizeof(head), "{\"w\":%.3f,\"t\":%.3f,\"ev\":\"%s\"", wall_locked(), t_lidar, ev);
        out_ << head << f.body() << "}\n";
        out_.flush();
    }

private:
    double wall_locked() const
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
    }
    std::mutex mtx_;
    std::ofstream out_;
    std::string path_;
    std::chrono::steady_clock::time_point t0_{};
};

#endif  // RELOC_LOG_H
