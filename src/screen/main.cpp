// rayneo-screen: head-tracked virtual screens on RayNeo glasses.
//
// Opens a fullscreen window on the glasses' display. Each screen is a screen-cast portal
// session (normally a new virtual monitor) drawn as a flat panel floating around you; the
// view counter-rotates with the head pose from rayneod so the panels stay put in space.
//
// This is the app to start: it brings up rayneod (head tracking) and rayneo-shortcuts
// (Meta+Space) when they aren't running already, and stops them again on exit.
//
// Control mode (toggled by rayneo-shortcuts, Meta+Space by default) selects the screen you
// are looking at and lets you move, resize, add and remove screens. Everything is also
// reachable with `rayneoctl screen <command>`; see App::command() for the list. The window
// itself ignores the keyboard (except with --windowed, for debugging).
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <poll.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <epoxy/gl.h>
#include <gio/gio.h>
#include <SDL3/SDL.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include "common/control_client.h"
#include "common/control_server.h"
#include "common/pose_shm.h"
#include "screen/capture.h"
#include "screen/portal.h"

extern char** environ;

using namespace rayneo;
namespace fs = std::filesystem;

namespace {

volatile std::sig_atomic_t g_stop = 0;

constexpr float kMoveStepDeg = 5.0f;
constexpr float kZoomStep = 1.1f;
constexpr float kGapDeg = 2.0f; // between neighbouring screens

struct Options {
    std::string display = "SmartGlasses";
    float fovDiagonalDeg = 46.0f; // RayNeo's figure for the Air series
    float scale = 0.85f;          // default screen width as a fraction of the horizontal view
    float predictMs = 14.0f;
    float stabilizeHz = 1.5f;     // One-Euro minimum cutoff; 0 disables stabilization
    float stabilizeBeta = 1.0f;   // Hz added per deg/s of head speed
    bool pick = false;
    bool windowed = false;
    bool noCapture = false;
    bool arrange = true;
};

void usage()
{
    std::fprintf(stderr,
                 "usage: rayneo-screen [options]\n"
                 "  --display NAME        part of the glasses' display name (default SmartGlasses)\n"
                 "  --fov DEG             diagonal field of view of the glasses (default 46)\n"
                 "  --scale F             default screen width as a fraction of the view (default 0.85)\n"
                 "  --predict MS          head motion prediction (default 14)\n"
                 "  --stabilize HZ        jitter filter cutoff while still, 0 = off (default 1.5)\n"
                 "  --stabilize-beta F    how fast the filter opens up with head speed (default 1.0)\n"
                 "  --pick                forget saved screens and choose what to show again\n"
                 "  --no-arrange          don't rearrange KDE outputs for virtual screens\n"
                 "  --no-capture          show a test grid instead of screens\n"
                 "  --windowed            open a normal window on the current display (debugging)\n");
}

bool parseArgs(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (a == "--display" && (v = next()))
            o.display = v;
        else if (a == "--fov" && (v = next()))
            o.fovDiagonalDeg = std::strtof(v, nullptr);
        else if (a == "--scale" && (v = next()))
            o.scale = std::strtof(v, nullptr);
        else if (a == "--predict" && (v = next()))
            o.predictMs = std::strtof(v, nullptr);
        else if (a == "--stabilize" && (v = next()))
            o.stabilizeHz = std::strtof(v, nullptr);
        else if (a == "--stabilize-beta" && (v = next()))
            o.stabilizeBeta = std::strtof(v, nullptr);
        else if (a == "--pick")
            o.pick = true;
        else if (a == "--windowed")
            o.windowed = true;
        else if (a == "--no-capture")
            o.noCapture = true;
        else if (a == "--no-arrange")
            o.arrange = false;
        else
            return false;
    }
    return o.fovDiagonalDeg > 5 && o.fovDiagonalDeg < 170 && o.scale > 0.05f && o.scale < 5.0f &&
           o.stabilizeHz >= 0 && o.stabilizeBeta >= 0;
}

uint64_t nowNs()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

// ---------------------------------------------------------------------------------------
// Saved layout: ~/.config/rayneo/screens.conf ("slot yaw pitch scale" per line) and one
// portal restore token per slot, so screens come back without the dialog.

fs::path configDir()
{
    const char* xdg = std::getenv("XDG_CONFIG_HOME");
    return ((xdg && *xdg) ? fs::path(xdg) : fs::path(std::getenv("HOME")) / ".config") / "rayneo";
}

fs::path tokenPath(int slot) { return configDir() / ("screen-" + std::to_string(slot) + ".token"); }

std::string loadToken(int slot)
{
    std::ifstream f(tokenPath(slot));
    std::string t;
    std::getline(f, t);
    return t;
}

void saveToken(int slot, const std::string& token)
{
    std::error_code ec;
    fs::create_directories(configDir(), ec);
    std::ofstream(tokenPath(slot)) << token << "\n";
}

struct Placement {
    int slot = 0;
    float yawDeg = 0;   // + is to the left
    float pitchDeg = 0; // + is up
    float scale = 0.85f;
};

std::vector<Placement> loadLayout()
{
    std::vector<Placement> out;
    std::ifstream f(configDir() / "screens.conf");
    std::string line;
    while (std::getline(f, line)) {
        std::istringstream ss(line);
        Placement p;
        if (line.empty() || line[0] == '#' || !(ss >> p.slot >> p.yawDeg >> p.pitchDeg >> p.scale))
            continue;
        if (p.scale > 0.05f && p.scale < 5.0f)
            out.push_back(p);
    }
    return out;
}

// ---------------------------------------------------------------------------------------
// Portal sessions are started on a worker thread: the dialog can stay open for a while and
// the glasses must keep rendering meanwhile.

struct SessionResult {
    Placement placement;
    std::unique_ptr<ScreenCastPortal> portal;
    int fd = -1;
    std::string error;
};

class PortalWorker {
public:
    PortalWorker() : thread_([this] { run(); }) {}

    ~PortalWorker()
    {
        {
            std::lock_guard<std::mutex> lk(m_);
            stop_ = true;
        }
        cancel_ = true; // give up on a dialog that is still open
        cv_.notify_all();
        if (GMainContext* ctx = ctx_.load())
            g_main_context_wakeup(ctx);
        thread_.join();
    }

    void request(const Placement& p, const std::string& token)
    {
        {
            std::lock_guard<std::mutex> lk(m_);
            jobs_.push_back({p, token});
            pending_++;
        }
        cv_.notify_all();
    }

    bool take(SessionResult& out)
    {
        std::lock_guard<std::mutex> lk(m_);
        if (done_.empty())
            return false;
        out = std::move(done_.front());
        done_.pop_front();
        pending_--;
        return true;
    }

    int pending() const { return pending_.load(); }

private:
    struct Job {
        Placement placement;
        std::string token;
    };

    void run()
    {
        GMainContext* ctx = g_main_context_new();
        g_main_context_push_thread_default(ctx);
        ctx_ = ctx;
        for (;;) {
            Job job;
            {
                std::unique_lock<std::mutex> lk(m_);
                cv_.wait(lk, [&] { return stop_ || !jobs_.empty(); });
                if (stop_)
                    break;
                job = jobs_.front();
                jobs_.pop_front();
            }
            SessionResult r;
            r.placement = job.placement;
            r.portal = std::make_unique<ScreenCastPortal>();
            r.portal->setCancelFlag(&cancel_);
            if (r.portal->start(job.token, r.error))
                r.fd = r.portal->openPipeWireRemote(r.error);
            std::lock_guard<std::mutex> lk(m_);
            done_.push_back(std::move(r));
        }
        ctx_ = nullptr;
        g_main_context_pop_thread_default(ctx);
        g_main_context_unref(ctx);
    }

    std::atomic<bool> cancel_{false};
    std::atomic<GMainContext*> ctx_{nullptr};
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<Job> jobs_;
    std::deque<SessionResult> done_;
    std::atomic<int> pending_{0};
    bool stop_ = false;
    std::thread thread_;
};

// ---------------------------------------------------------------------------------------
// Helper programs are taken from this executable's directory (build tree or install
// prefix), falling back to PATH.

pid_t spawnTool(const std::string& name, const std::vector<std::string>& args = {})
{
    std::error_code ec;
    const fs::path self = fs::read_symlink("/proc/self/exe", ec);
    std::string tool = name;
    if (!ec && fs::exists(self.parent_path() / name))
        tool = (self.parent_path() / name).string();
    std::vector<char*> argv{const_cast<char*>(tool.c_str())};
    for (const std::string& a : args)
        argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    pid_t pid = -1;
    if (posix_spawnp(&pid, tool.c_str(), nullptr, nullptr, argv.data(), environ) != 0) {
        std::fprintf(stderr, "cannot run %s\n", tool.c_str());
        return -1;
    }
    return pid;
}

bool dbusNameHasOwner(const char* name)
{
    GDBusConnection* bus = g_bus_get_sync(G_BUS_TYPE_SESSION, nullptr, nullptr);
    if (!bus)
        return false;
    GVariant* r = g_dbus_connection_call_sync(bus, "org.freedesktop.DBus", "/org/freedesktop/DBus",
                                              "org.freedesktop.DBus", "NameHasOwner", g_variant_new("(s)", name),
                                              G_VARIANT_TYPE("(b)"), G_DBUS_CALL_FLAGS_NONE, 1000, nullptr, nullptr);
    gboolean has = FALSE;
    if (r) {
        g_variant_get(r, "(b)", &has);
        g_variant_unref(r);
    }
    g_object_unref(bus);
    return has;
}

// rayneod (head tracking) and rayneo-shortcuts (Meta+Space) are started with the app when
// they aren't already running, and stopped on exit only if the app started them.
class Companion {
public:
    Companion(const char* name, bool (*running)()) : name_(name), running_(running) {}

    void ensure()
    {
        if (running_()) {
            std::fprintf(stderr, "%s: already running\n", name_);
            return;
        }
        pid_ = spawnTool(name_);
        if (pid_ > 0)
            std::fprintf(stderr, "%s: started (pid %d)\n", name_, pid_);
    }

    void stop()
    {
        if (pid_ <= 0)
            return;
        kill(pid_, SIGTERM);
        for (int i = 0; i < 30; i++) { // up to 3 s to switch the IMU off etc.
            if (waitpid(pid_, nullptr, WNOHANG) == pid_) {
                pid_ = -1;
                return;
            }
            usleep(100000);
        }
        kill(pid_, SIGKILL);
        waitpid(pid_, nullptr, 0);
        pid_ = -1;
    }

private:
    const char* name_;
    bool (*running_)();
    pid_t pid_ = -1;
};

constexpr const char* kShortcutsBusName = "org.rayneolinux.Shortcuts"; // claimed by rayneo-shortcuts

// ---------------------------------------------------------------------------------------
// rayneo-arrange lines up KDE outputs as desktop | glasses | virtual screens. Run without
// blocking the render loop.

class Arranger {
public:
    void request() { wanted_ = true; }

    void poll()
    {
        if (pid_ > 0) {
            int status;
            if (waitpid(pid_, &status, WNOHANG) == 0)
                return;
            pid_ = -1;
        }
        if (wanted_) {
            wanted_ = false;
            pid_ = spawn(false);
        }
    }

    void restoreAndWait()
    {
        if (pid_ > 0)
            waitpid(pid_, nullptr, 0);
        pid_ = spawnTool("rayneo-arrange", {"--restore"});
        if (pid_ > 0)
            waitpid(pid_, nullptr, 0);
        pid_ = -1;
    }

private:
    static pid_t spawn(bool restore) { return spawnTool("rayneo-arrange", restore ? std::vector<std::string>{"--restore"} : std::vector<std::string>{}); }

    bool wanted_ = false;
    pid_t pid_ = -1;
};

// ---------------------------------------------------------------------------------------

SDL_DisplayID findDisplay(const std::string& wanted)
{
    int n = 0;
    SDL_DisplayID* ids = SDL_GetDisplays(&n);
    SDL_DisplayID found = 0;
    std::string lw = wanted;
    std::transform(lw.begin(), lw.end(), lw.begin(), ::tolower);
    for (int i = 0; i < n; i++) {
        std::string name = SDL_GetDisplayName(ids[i]) ? SDL_GetDisplayName(ids[i]) : "";
        SDL_Rect r{};
        SDL_GetDisplayBounds(ids[i], &r);
        std::fprintf(stderr, "display %u: '%s' at %d,%d %dx%d\n", ids[i], name.c_str(), r.x, r.y, r.w, r.h);
        std::transform(name.begin(), name.end(), name.begin(), ::tolower);
        if (!found && name.find(lw) != std::string::npos)
            found = ids[i];
    }
    SDL_free(ids);
    return found;
}

GLuint compile(GLenum type, const char* src)
{
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        std::fprintf(stderr, "shader: %s\n", log);
    }
    return s;
}

const char* kVertex = R"(#version 330 core
layout(location = 0) in vec2 aPos;
uniform mat4 uMvp;
out vec2 vUv;
void main() {
    vUv = vec2(aPos.x * 0.5 + 0.5, 0.5 - aPos.y * 0.5);
    gl_Position = uMvp * vec4(aPos, 0.0, 1.0);
}
)";

// Captured screen, or a grid while waiting for it; uHighlight draws the control-mode frame.
const char* kFragment = R"(#version 330 core
in vec2 vUv;
uniform sampler2D uTex;
uniform int uHasTex;
uniform int uHighlight;
uniform vec2 uGrid;
uniform vec2 uBorder;
out vec4 oColor;
void main() {
    vec3 c;
    if (uHasTex == 1) {
        c = texture(uTex, vUv).rgb;
    } else {
        vec2 g = abs(fract(vUv * uGrid) - 0.5);
        float line = step(0.5 - 0.02 * uGrid.x / 16.0, max(g.x, g.y));
        c = mix(vec3(0.05, 0.07, 0.10), vec3(0.2, 0.55, 0.9), line);
        float cross = step(abs(vUv.x - 0.5), 0.002) + step(abs(vUv.y - 0.5), 0.004);
        c = mix(c, vec3(1.0), clamp(cross, 0.0, 1.0));
    }
    vec2 edge = min(vUv, 1.0 - vUv);
    if (uHighlight == 1 && (edge.x < uBorder.x || edge.y < uBorder.y))
        c = vec3(1.0, 0.62, 0.12);
    oColor = vec4(c, 1.0);
}
)";

// One-Euro filter on orientation: heavy smoothing while the head is nearly still (kills
// the tremble that makes text waver), almost none while it really moves (no drag).
class Stabilizer {
public:
    Stabilizer(float minCutoffHz, float beta) : minCutoff_(minCutoffHz), beta_(beta) {}

    glm::quat apply(const glm::quat& q, float speedDegS, float dt)
    {
        if (minCutoff_ <= 0.0f)
            return q;
        if (!init_ || dt <= 0.0f) {
            init_ = true;
            state_ = q;
            speed_ = speedDegS;
            return q;
        }
        speed_ += alpha(10.0f, dt) * (speedDegS - speed_);
        const glm::quat target = glm::dot(state_, q) < 0.0f ? -q : q;
        state_ = glm::normalize(glm::slerp(state_, target, alpha(minCutoff_ + beta_ * speed_, dt)));
        return state_;
    }

    void reset() { init_ = false; }

private:
    static float alpha(float cutoffHz, float dt)
    {
        const float tau = 1.0f / (6.2831853f * cutoffHz);
        return 1.0f / (1.0f + tau / dt);
    }

    float minCutoff_, beta_;
    bool init_ = false;
    glm::quat state_{1, 0, 0, 0};
    float speed_ = 0.0f;
};

// A captured source shown as a panel in space.
struct Screen {
    Placement place;
    std::unique_ptr<ScreenCastPortal> portal;
    rn_capture* capture = nullptr;
    const char* error = nullptr;
    GLuint tex = 0;
    int width = 0, height = 0;
    uint64_t serial = 0;

    Screen() = default;
    Screen(Screen&&) = default;
    Screen& operator=(Screen&&) = default;

    void release()
    {
        if (capture)
            rn_capture_stop(capture);
        capture = nullptr;
        if (portal)
            portal->close();
        portal.reset();
        if (tex)
            glDeleteTextures(1, &tex);
        tex = 0;
    }

    void upload(float maxAniso)
    {
        if (!capture || error)
            return;
        if (rn_capture_failed(capture, &error)) {
            std::fprintf(stderr, "screen %d: capture stopped: %s\n", place.slot, error);
            return;
        }
        int w = 0, h = 0;
        rn_pixel_order order;
        const uint8_t* px = rn_capture_lock_frame(capture, &serial, &w, &h, &order);
        if (!px)
            return;
        if (!tex || w != width || h != height) {
            if (tex)
                glDeleteTextures(1, &tex);
            glGenTextures(1, &tex);
            glBindTexture(GL_TEXTURE_2D, tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_BGRA, GL_UNSIGNED_BYTE, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            if (maxAniso > 1.0f)
                glTexParameterf(GL_TEXTURE_2D, 0x84FE /* GL_TEXTURE_MAX_ANISOTROPY */, std::min(maxAniso, 16.0f));
            width = w;
            height = h;
            std::fprintf(stderr, "screen %d: %dx%d\n", place.slot, w, h);
        }
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, order == RN_PIXELS_BGRA ? GL_BGRA : GL_RGBA, GL_UNSIGNED_BYTE, px);
        rn_capture_unlock(capture);
        glGenerateMipmap(GL_TEXTURE_2D);
    }

    float aspect() const { return (tex && height > 0) ? static_cast<float>(width) / height : 16.0f / 9.0f; }
};

glm::quat placementRotation(const Placement& p)
{
    return glm::angleAxis(glm::radians(p.yawDeg), glm::vec3(0, 1, 0)) *
           glm::angleAxis(glm::radians(p.pitchDeg), glm::vec3(1, 0, 0));
}

// Yaw (left +) and pitch (up +) of where the head looks, in degrees.
glm::vec2 gazeYawPitch(const glm::quat& head)
{
    const glm::vec3 f = head * glm::vec3(0, 0, -1);
    return glm::degrees(glm::vec2(std::atan2(-f.x, -f.z), std::asin(std::clamp(f.y, -1.0f, 1.0f))));
}

class App {
public:
    App(const Options& opt) : opt_(opt), stabilizer_(opt.stabilizeHz, opt.stabilizeBeta)
    {
        const float diag = std::hypot(16.0f, 9.0f);
        const float tanD = std::tan(glm::radians(opt.fovDiagonalDeg) * 0.5f);
        tanH_ = tanD * 16.0f / diag;
        vfov_ = 2.0f * std::atan(tanD * 9.0f / diag);
    }

    // Screens saved from last time (or one new one) are requested from the portal.
    void startScreens()
    {
        if (opt_.noCapture) {
            Screen s;
            s.place.scale = opt_.scale;
            screens_.push_back(std::move(s));
            return;
        }
        std::vector<Placement> layout = opt_.pick ? std::vector<Placement>{} : loadLayout();
        // Older versions kept a single token under another name.
        const fs::path legacy = configDir() / "screencast-restore-token";
        std::error_code ec;
        if (layout.empty() && !opt_.pick && fs::exists(legacy, ec) && !fs::exists(tokenPath(0), ec))
            fs::rename(legacy, tokenPath(0), ec);
        if (layout.empty())
            layout.push_back(Placement{0, 0, 0, opt_.scale});
        for (const Placement& p : layout)
            requestScreen(p, opt_.pick ? "" : loadToken(p.slot));
    }

    void tick(SDL_Window* win)
    {
        acceptSessions();
        arranger_.poll();
        for (Screen& s : screens_)
            s.upload(maxAniso_);
        updateHead();
        draw(win);
    }

    void stop()
    {
        saveLayout();
        for (Screen& s : screens_)
            s.release();
        const bool restore = arrangedOnce_;
        screens_.clear();
        if (restore)
            arranger_.restoreAndWait(); // glasses back to a normal monitor
    }

    void initGl()
    {
        prog_ = glCreateProgram();
        glAttachShader(prog_, compile(GL_VERTEX_SHADER, kVertex));
        glAttachShader(prog_, compile(GL_FRAGMENT_SHADER, kFragment));
        glLinkProgram(prog_);
        uMvp_ = glGetUniformLocation(prog_, "uMvp");
        uHasTex_ = glGetUniformLocation(prog_, "uHasTex");
        uHighlight_ = glGetUniformLocation(prog_, "uHighlight");
        uGrid_ = glGetUniformLocation(prog_, "uGrid");
        uBorder_ = glGetUniformLocation(prog_, "uBorder");
        uTex_ = glGetUniformLocation(prog_, "uTex");
        const float quad[] = {-1, -1, 1, -1, -1, 1, 1, 1};
        GLuint vbo;
        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo);
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof quad, quad, GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
        if (epoxy_has_gl_extension("GL_EXT_texture_filter_anisotropic") || epoxy_gl_version() >= 46)
            glGetFloatv(0x84FF /* GL_MAX_TEXTURE_MAX_ANISOTROPY */, &maxAniso_);
    }

    bool quit = false;

    // Commands from the control socket, rayneo-shortcuts and the window's own keys.
    std::string command(const std::string& line)
    {
        const auto w = splitWords(line);
        if (w.empty())
            return "error: empty command";
        const std::string& cmd = w[0];
        const std::string arg = w.size() > 1 ? w[1] : "";
        auto setFlag = [&](bool& flag) -> bool {
            if (arg == "on")
                flag = true;
            else if (arg == "off")
                flag = false;
            else if (arg.empty() || arg == "toggle")
                flag = !flag;
            else
                return false;
            return true;
        };

        if (cmd == "control") {
            const bool was = control_;
            if (!setFlag(control_))
                return "error: control on|off|toggle";
            if (control_ && !was)
                selected_ = gazedScreen();
            return control_ ? "control: on" : "control: off";
        }
        if (cmd == "zoom" || cmd == "move" || cmd == "center" || cmd == "remove") {
            Screen* s = target();
            if (!s)
                return "error: no screen";
            if (cmd == "zoom" && arg == "in")
                s->place.scale = std::min(s->place.scale * kZoomStep, 4.0f);
            else if (cmd == "zoom" && arg == "out")
                s->place.scale = std::max(s->place.scale / kZoomStep, 0.1f);
            else if (cmd == "zoom" && arg == "reset")
                s->place.scale = opt_.scale;
            else if (cmd == "move" && arg == "left")
                s->place.yawDeg += kMoveStepDeg;
            else if (cmd == "move" && arg == "right")
                s->place.yawDeg -= kMoveStepDeg;
            else if (cmd == "move" && arg == "up")
                s->place.pitchDeg = std::min(s->place.pitchDeg + kMoveStepDeg, 80.0f);
            else if (cmd == "move" && arg == "down")
                s->place.pitchDeg = std::max(s->place.pitchDeg - kMoveStepDeg, -80.0f);
            else if (cmd == "center") {
                const glm::vec2 g = gazeYawPitch(head_);
                s->place.yawDeg = g.x;
                s->place.pitchDeg = g.y;
            } else if (cmd == "remove") {
                removeScreen(s);
            } else {
                return "error: zoom in|out|reset, move left|right|up|down, center, remove";
            }
            saveLayout();
            return "ok";
        }
        if (cmd == "next") {
            if (!screens_.empty())
                selected_ = (selected_ + 1) % static_cast<int>(screens_.size());
            return "ok";
        }
        if (cmd == "add") {
            if (opt_.noCapture)
                return "error: --no-capture";
            requestScreen(placementForNew(), "");
            return "ok: choose what to show in the dialog";
        }
        if (cmd == "follow") {
            const bool was = follow_;
            if (!setFlag(follow_))
                return "error: follow on|off|toggle";
            if (was && !follow_)
                sendControl("recenter"); // leave the screens where you are looking now
            return follow_ ? "ok: AR screens follow your head" : "ok: AR screens stay in space";
        }
        if (cmd == "hide") {
            if (!setFlag(hidden_))
                return "error: hide on|off|toggle";
            return hidden_ ? "ok: AR screens hidden" : "ok: AR screens shown";
        }
        if (cmd == "reset") { // way back from anything confusing: visible, in space, in front
            hidden_ = false;
            follow_ = false;
            sendControl("recenter");
            return "ok: AR view reset";
        }
        if (cmd == "recenter")
            return sendControl("recenter") ? "ok" : "error: rayneod not running";
        if (cmd == "status")
            return status();
        if (cmd == "quit") {
            quit = true;
            return "ok";
        }
        return "error: unknown command '" + line + "'";
    }

private:
    void requestScreen(const Placement& p, const std::string& token)
    {
        pending_.push_back(p);
        worker_.request(p, token);
    }

    void acceptSessions()
    {
        SessionResult r;
        while (worker_.take(r)) {
            pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                          [&](const Placement& p) { return p.slot == r.placement.slot; }),
                           pending_.end());
            if (r.fd < 0) {
                std::fprintf(stderr, "screen %d: %s\n", r.placement.slot, r.error.c_str());
                continue; // cancelled or refused: the slot is dropped from the layout
            }
            if (!r.portal->restoreToken().empty())
                saveToken(r.placement.slot, r.portal->restoreToken());
            std::fprintf(stderr, "screen %d: node %u, %dx%d at %d,%d, source type %u\n", r.placement.slot,
                         r.portal->nodeId(), r.portal->width(), r.portal->height(), r.portal->x(), r.portal->y(),
                         r.portal->sourceType());
            Screen s;
            s.place = r.placement;
            s.capture = rn_capture_start(r.fd, r.portal->nodeId());
            const bool isVirtual = r.portal->sourceType() == 4;
            s.portal = std::move(r.portal);
            screens_.push_back(std::move(s));
            std::sort(screens_.begin(), screens_.end(),
                      [](const Screen& a, const Screen& b) { return a.place.slot < b.place.slot; });
            if (isVirtual && opt_.arrange) {
                arranger_.request();
                arrangedOnce_ = true;
            }
            saveLayout();
        }
    }

    int freeSlot() const
    {
        auto used = [&](int slot) {
            return std::any_of(screens_.begin(), screens_.end(), [&](const Screen& s) { return s.place.slot == slot; }) ||
                   std::any_of(pending_.begin(), pending_.end(), [&](const Placement& p) { return p.slot == slot; });
        };
        int slot = 0;
        while (used(slot))
            slot++;
        return slot;
    }

    float halfWidthDeg(float scale) const { return glm::degrees(std::atan(tanH_ * scale)); }

    // New screens go to the right of the selected (or looked-at) one, else straight ahead.
    Placement placementForNew() const
    {
        Placement p{freeSlot(), 0, 0, opt_.scale};
        const int ref = (control_ && selected_ >= 0) ? selected_ : gazedScreen();
        if (ref >= 0) {
            const Placement& r = screens_[ref].place;
            p.yawDeg = r.yawDeg - (halfWidthDeg(r.scale) + halfWidthDeg(p.scale) + kGapDeg);
            p.pitchDeg = r.pitchDeg;
        } else {
            const glm::vec2 g = gazeYawPitch(head_);
            p.yawDeg = g.x;
            p.pitchDeg = g.y;
        }
        return p;
    }

    void removeScreen(Screen* s)
    {
        const int slot = s->place.slot;
        s->release();
        std::error_code ec;
        fs::remove(tokenPath(slot), ec);
        screens_.erase(std::remove_if(screens_.begin(), screens_.end(), [&](const Screen& x) { return &x == s; }),
                       screens_.end());
        selected_ = -1;
        if (opt_.arrange)
            arranger_.request();
    }

    Screen* target()
    {
        int i = (control_ && selected_ >= 0 && selected_ < static_cast<int>(screens_.size())) ? selected_ : gazedScreen();
        return i >= 0 ? &screens_[i] : nullptr;
    }

    // The screen closest to where the head points (any direction: there's always one).
    int gazedScreen() const
    {
        const glm::vec3 f = head_ * glm::vec3(0, 0, -1);
        int best = -1;
        float bestDot = -2.0f;
        for (size_t i = 0; i < screens_.size(); i++) {
            const float d = glm::dot(f, placementRotation(screens_[i].place) * glm::vec3(0, 0, -1));
            if (d > bestDot) {
                bestDot = d;
                best = static_cast<int>(i);
            }
        }
        return best;
    }

    void saveLayout() const
    {
        if (opt_.noCapture)
            return;
        std::error_code ec;
        fs::create_directories(configDir(), ec);
        std::ofstream f(configDir() / "screens.conf");
        f << "# slot yaw(left+) pitch(up+) scale  -- written by rayneo-screen\n";
        auto line = [&](const Placement& p) {
            f << p.slot << " " << p.yawDeg << " " << p.pitchDeg << " " << p.scale << "\n";
        };
        for (const Screen& s : screens_)
            line(s.place);
        for (const Placement& p : pending_) // still waiting on the portal: keep them
            line(p);
    }

    std::string status() const
    {
        std::string out;
        char buf[200];
        std::snprintf(buf, sizeof buf, "control mode: %s\nfollow head: %s\nhidden: %s\npending dialogs: %d\n",
                      control_ ? "on" : "off", follow_ ? "yes" : "no", hidden_ ? "yes" : "no", worker_.pending());
        out += buf;
        const int gazed = gazedScreen();
        for (size_t i = 0; i < screens_.size(); i++) {
            const Screen& s = screens_[i];
            std::snprintf(buf, sizeof buf, "screen %d: %dx%d, yaw %.0f pitch %.0f, size %.2f%s%s\n", s.place.slot,
                          s.width, s.height, s.place.yawDeg, s.place.pitchDeg, s.place.scale,
                          static_cast<int>(i) == gazed ? ", looked at" : "",
                          control_ && static_cast<int>(i) == selected_ ? ", selected" : "");
            out += buf;
        }
        return out;
    }

    // Head pose predicted to when the frame will be on screen, then stabilized. While
    // samples are missing (IMU paused, glasses asleep, rayneod restarting) it holds.
    void updateHead()
    {
        const uint64_t now = nowNs();
        const float frameDt = std::clamp(static_cast<float>((now - lastFrameNs_) * 1e-9), 0.0f, 0.1f);
        lastFrameNs_ = now;
        float speedDegS = 0.0f;
        PoseData d{};
        if (pose_.open() && pose_.read(d)) {
            staleFrames_ = (d.sampleCount == lastSampleCount_) ? staleFrames_ + 1 : 0;
            lastSampleCount_ = d.sampleCount;
            if (staleFrames_ > 240)
                pose_.close(); // rayneod may have restarted: remap
            if (d.recenterCount != lastRecenterCount_) {
                lastRecenterCount_ = d.recenterCount;
                stabilizer_.reset(); // jump straight to the new center, don't glide there
            }
            if ((d.flags & kPoseImuStreaming) && staleFrames_ < 30) {
                if (!recenteredOnce_ && (d.flags & kPoseBiasCalibrated)) {
                    sendControl("recenter"); // start with the layout straight ahead
                    recenteredOnce_ = true;
                }
                lastHead_ = glm::quat(d.qRelative[3], d.qRelative[0], d.qRelative[1], d.qRelative[2]);
                haveHead_ = true;
                const glm::vec3 w(d.angularVelocity[0], d.angularVelocity[1], d.angularVelocity[2]);
                speedDegS = glm::degrees(glm::length(w));
                float dt = static_cast<float>(static_cast<double>(now - d.timestampNs) * 1e-9) + opt_.predictMs * 1e-3f;
                dt = std::clamp(dt, 0.0f, 0.05f);
                const float angle = glm::length(w) * dt;
                predicted_ = angle > 1e-6f ? lastHead_ * glm::angleAxis(angle, w / glm::length(w)) : lastHead_;
            } else {
                predicted_ = lastHead_;
            }
        }
        head_ = haveHead_ ? stabilizer_.apply(predicted_, speedDegS, frameDt) : glm::quat(1, 0, 0, 0);
    }

    void draw(SDL_Window* win)
    {
        int pw = 0, ph = 0;
        SDL_GetWindowSizeInPixels(win, &pw, &ph);
        glViewport(0, 0, pw, ph);
        glClearColor(0, 0, 0, 1); // black is see-through on the glasses
        glClear(GL_COLOR_BUFFER_BIT);
        if (hidden_)
            return;
        const float aspect = ph > 0 ? static_cast<float>(pw) / static_cast<float>(ph) : 16.0f / 9.0f;
        const glm::mat4 proj = glm::perspective(vfov_, aspect, 0.05f, 100.0f);
        const glm::mat4 view = glm::mat4_cast(glm::conjugate(follow_ ? glm::quat(1, 0, 0, 0) : head_));
        glUseProgram(prog_);
        glUniform2f(uGrid_, 16.0f, 9.0f);
        glUniform1i(uTex_, 0);
        glActiveTexture(GL_TEXTURE0);
        glBindVertexArray(vao_);
        for (size_t i = 0; i < screens_.size(); i++) {
            const Screen& s = screens_[i];
            const float halfW = tanH_ * s.place.scale; // panels sit one unit away
            const float halfH = halfW / s.aspect();
            const glm::mat4 model = glm::mat4_cast(placementRotation(s.place)) *
                                    glm::scale(glm::translate(glm::mat4(1), glm::vec3(0, 0, -1)), glm::vec3(halfW, halfH, 1));
            const glm::mat4 mvp = proj * view * model;
            glUniformMatrix4fv(uMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glUniform1i(uHasTex_, s.tex ? 1 : 0);
            glUniform1i(uHighlight_, control_ && static_cast<int>(i) == selected_ ? 1 : 0);
            // Frame about 6 px wide on the glasses, whatever the panel size.
            const float px = 6.0f / (pw * s.place.scale);
            glUniform2f(uBorder_, px, px * s.aspect());
            glBindTexture(GL_TEXTURE_2D, s.tex);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }
    }

    Options opt_;
    PortalWorker worker_;
    Arranger arranger_;
    std::vector<Screen> screens_;
    std::vector<Placement> pending_; // requested from the portal, not here yet
    bool arrangedOnce_ = false;
    bool control_ = false, follow_ = false, hidden_ = false;
    int selected_ = -1;

    PoseReader pose_;
    Stabilizer stabilizer_;
    glm::quat head_{1, 0, 0, 0}, lastHead_{1, 0, 0, 0}, predicted_{1, 0, 0, 0};
    bool haveHead_ = false, recenteredOnce_ = false;
    uint32_t lastSampleCount_ = 0, lastRecenterCount_ = 0;
    int staleFrames_ = 0;
    uint64_t lastFrameNs_ = nowNs();

    float tanH_ = 0, vfov_ = 0, maxAniso_ = 1.0f;
    GLuint prog_ = 0, vao_ = 0;
    GLint uMvp_ = -1, uHasTex_ = -1, uHighlight_ = -1, uGrid_ = -1, uBorder_ = -1, uTex_ = -1;
};

} // namespace

int main(int argc, char** argv)
{
    Options opt;
    if (!parseArgs(argc, argv, opt)) {
        usage();
        return 2;
    }
    signal(SIGINT, [](int) { g_stop = 1; });
    signal(SIGTERM, [](int) { g_stop = 1; });
    signal(SIGPIPE, SIG_IGN);

    ControlServer control;
    {
        std::string err;
        if (!control.open(screenSocketPath(), err)) {
            std::fprintf(stderr, "rayneo-screen: %s\n", err.c_str());
            return 1;
        }
    }

    // Head tracking first, so the IMU calibrates while the screens come up.
    Companion driver("rayneod", [] { return sendControl("status"); });
    Companion shortcuts("rayneo-shortcuts", [] { return dbusNameHasOwner(kShortcutsBusName); });
    driver.ensure();
    shortcuts.ensure();

    SDL_SetHint(SDL_HINT_APP_ID, "rayneo-screen");
    // The window sits on an output the mouse can't reach: it must never take the keyboard
    // (keys typed for other apps would land in it).
    SDL_SetHint(SDL_HINT_WINDOW_ACTIVATE_WHEN_SHOWN, "0");
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
        return 1;
    }
    SDL_DisplayID display = findDisplay(opt.display);
    if (!display && !opt.windowed) {
        std::fprintf(stderr, "no display matching '%s' (use --display or --windowed)\n", opt.display.c_str());
        return 1;
    }
    SDL_Rect bounds{0, 0, 1920, 1080};
    if (display)
        SDL_GetDisplayBounds(display, &bounds);

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    SDL_PropertiesID props = SDL_CreateProperties();
    SDL_SetStringProperty(props, SDL_PROP_WINDOW_CREATE_TITLE_STRING, "RayNeo Screen");
    if (display && !opt.windowed) {
        SDL_SetNumberProperty(props, SDL_PROP_WINDOW_CREATE_X_NUMBER, SDL_WINDOWPOS_CENTERED_DISPLAY(display));
        SDL_SetNumberProperty(props, SDL_PROP_WINDOW_CREATE_Y_NUMBER, SDL_WINDOWPOS_CENTERED_DISPLAY(display));
        SDL_SetBooleanProperty(props, SDL_PROP_WINDOW_CREATE_FULLSCREEN_BOOLEAN, true);
        SDL_SetBooleanProperty(props, SDL_PROP_WINDOW_CREATE_BORDERLESS_BOOLEAN, true);
        SDL_SetBooleanProperty(props, SDL_PROP_WINDOW_CREATE_FOCUSABLE_BOOLEAN, false);
    }
    SDL_SetNumberProperty(props, SDL_PROP_WINDOW_CREATE_WIDTH_NUMBER, opt.windowed ? 1280 : bounds.w);
    SDL_SetNumberProperty(props, SDL_PROP_WINDOW_CREATE_HEIGHT_NUMBER, opt.windowed ? 720 : bounds.h);
    SDL_SetBooleanProperty(props, SDL_PROP_WINDOW_CREATE_OPENGL_BOOLEAN, true);
    SDL_SetBooleanProperty(props, SDL_PROP_WINDOW_CREATE_RESIZABLE_BOOLEAN, opt.windowed);
    SDL_Window* win = SDL_CreateWindowWithProperties(props);
    SDL_DestroyProperties(props);
    if (!win) {
        std::fprintf(stderr, "window: %s\n", SDL_GetError());
        return 1;
    }
    SDL_GLContext gl = SDL_GL_CreateContext(win);
    if (!gl) {
        std::fprintf(stderr, "GL context: %s\n", SDL_GetError());
        return 1;
    }
    SDL_GL_MakeCurrent(win, gl);
    if (!SDL_GL_SetSwapInterval(1))
        std::fprintf(stderr, "vsync unavailable: %s\n", SDL_GetError());
    // The cursor stays visible over the glasses' own output so it can be followed while
    // crossing it on the way to the virtual screens.
    std::fprintf(stderr, "GL: %s\n", reinterpret_cast<const char*>(glGetString(GL_RENDERER)));

    App app(opt);
    app.initGl();
    app.startScreens();

    while (!g_stop && !app.quit) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_EVENT_QUIT || ev.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED) {
                app.quit = true;
            } else if (ev.type == SDL_EVENT_KEY_DOWN && opt.windowed) { // debugging only
                switch (ev.key.key) {
                case SDLK_ESCAPE: case SDLK_Q: app.quit = true; break;
                case SDLK_R: case SDLK_SPACE: app.command("recenter"); break;
                case SDLK_EQUALS: case SDLK_PLUS: case SDLK_KP_PLUS: app.command("zoom in"); break;
                case SDLK_MINUS: case SDLK_KP_MINUS: app.command("zoom out"); break;
                case SDLK_0: app.command("zoom reset"); break;
                case SDLK_F: case SDLK_T: app.command("follow toggle"); break;
                case SDLK_H: app.command("hide toggle"); break;
                default: break;
                }
            }
        }
        pollfd p{control.fd(), POLLIN, 0};
        while (poll(&p, 1, 0) > 0 && (p.revents & POLLIN))
            control.serveOne([&](const std::string& line) { return app.command(line); });
        app.tick(win);
        SDL_GL_SwapWindow(win);
    }

    app.stop();
    SDL_GL_DestroyContext(gl);
    SDL_DestroyWindow(win);
    SDL_Quit();
    shortcuts.stop();
    driver.stop();
    return 0;
}
