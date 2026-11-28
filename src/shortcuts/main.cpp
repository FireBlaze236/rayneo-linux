// rayneo-shortcuts: KDE global shortcuts for rayneo-screen.
//
// One shortcut is always active: Meta+Space toggles control mode (it starts rayneo-screen
// first if it isn't running). While control mode is on, plain keys are grabbed globally
// and act on the screen you were looking at; leaving control mode releases them, so the
// keyboard is back to normal immediately:
//
//   Arrows     move the screen around you        Enter   bring it in front of you
//   + / -      bigger / smaller                  0       default size
//   Tab        select the next screen            Home    recenter everything
//   N          add a virtual screen              Delete  close the screen
//   F          screens follow your head          H       hide / show all screens
//   Q          quit (glasses back to a normal monitor)
//   Esc or Meta+Space   leave control mode (also after 30 s without a key)
//
// All shortcuts can be changed in System Settings > Keyboard > Shortcuts > RayNeo AR Screens.
#include <QAction>
#include <QDBusConnection>
#include <QGuiApplication>
#include <QKeySequence>
#include <QProcess>
#include <QTimer>

#include <KGlobalAccel>

#include <csignal>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "common/control_client.h"

using namespace rayneo;

namespace {

volatile std::sig_atomic_t g_stop = 0;

struct ModalKey {
    const char* id;
    const char* text;
    std::vector<int> keys;
    const char* command; // sent to rayneo-screen; nullptr = leave control mode
    bool leaveAfter = false;
};

const std::vector<ModalKey> kModalKeys = {
    {"move-left", "Move screen left", {Qt::Key_Left}, "move left"},
    {"move-right", "Move screen right", {Qt::Key_Right}, "move right"},
    {"move-up", "Move screen up", {Qt::Key_Up}, "move up"},
    {"move-down", "Move screen down", {Qt::Key_Down}, "move down"},
    {"zoom-in", "Make screen bigger", {Qt::Key_Equal, Qt::Key_Plus}, "zoom in"},
    {"zoom-out", "Make screen smaller", {Qt::Key_Minus}, "zoom out"},
    {"zoom-reset", "Default screen size", {Qt::Key_0}, "zoom reset"},
    {"center", "Bring screen in front of you", {Qt::Key_Return, Qt::Key_Enter}, "center"},
    {"next", "Select next screen", {Qt::Key_Tab}, "next"},
    {"recenter", "Recenter all screens", {Qt::Key_Home}, "recenter"},
    {"add", "Add a virtual screen", {Qt::Key_N}, "add", true}, // the portal dialog needs the keys
    {"remove", "Close the screen", {Qt::Key_Delete}, "remove"},
    {"follow", "Screens follow your head", {Qt::Key_F}, "follow toggle"},
    {"hide", "Hide or show screens", {Qt::Key_H}, "hide toggle"},
    {"quit", "Quit AR screens", {Qt::Key_Q}, "quit", true},
    {"leave", "Leave control mode", {Qt::Key_Escape}, nullptr},
};

QList<QKeySequence> sequences(const std::vector<int>& keys)
{
    QList<QKeySequence> out;
    for (int k : keys)
        out.append(QKeySequence(k));
    return out;
}

std::string screenBinary()
{
    std::error_code ec;
    const auto self = std::filesystem::read_symlink("/proc/self/exe", ec);
    if (!ec && std::filesystem::exists(self.parent_path() / "rayneo-screen"))
        return (self.parent_path() / "rayneo-screen").string();
    return "rayneo-screen";
}

class Shortcuts : public QObject {
public:
    Shortcuts()
    {
        toggle_ = makeAction("control-mode", "Toggle screen control mode");
        const QList<QKeySequence> key{QKeySequence(Qt::META | Qt::Key_Space)};
        KGlobalAccel::self()->setDefaultShortcut(toggle_, key);
        KGlobalAccel::self()->setShortcut(toggle_, key); // keeps a binding changed in System Settings
        const auto active = KGlobalAccel::self()->shortcut(toggle_);
        std::fprintf(stderr, "control mode: %s\n",
                     active.isEmpty() ? "NO SHORTCUT (taken? set one in System Settings)"
                                      : active.first().toString().toUtf8().constData());
        connect(toggle_, &QAction::triggered, this, [this] { setControl(!control_); });

        for (const ModalKey& m : kModalKeys) {
            QAction* a = makeAction(m.id, m.text);
            KGlobalAccel::self()->setShortcut(a, {}, KGlobalAccel::NoAutoloading); // only grabbed in control mode
            connect(a, &QAction::triggered, this, [this, &m] { onModal(m); });
            modal_.push_back({a, &m});
        }

        idle_.setSingleShot(true);
        idle_.setInterval(30000);
        connect(&idle_, &QTimer::timeout, this, [this] { setControl(false); });
    }

    void releaseKeys() { grab(false); }

private:
    QAction* makeAction(const char* id, const char* text)
    {
        auto* a = new QAction(QString::fromUtf8(text), this);
        a->setObjectName(QString::fromLatin1(id));
        a->setProperty("componentName", QStringLiteral("rayneo-shortcuts"));
        a->setProperty("componentDisplayName", QStringLiteral("RayNeo AR Screens"));
        return a;
    }

    void setControl(bool on)
    {
        if (on) {
            std::string reply;
            if (!sendControl("control on", &reply, screenSocketPath())) {
                // Not running: start it; press the shortcut again once the screens are up.
                std::fprintf(stderr, "starting rayneo-screen\n");
                QProcess::startDetached(QString::fromStdString(screenBinary()), {});
                return;
            }
        } else if (control_) {
            sendControl("control off", nullptr, screenSocketPath());
        }
        control_ = on;
        grab(on);
        if (on)
            idle_.start();
        else
            idle_.stop();
    }

    void grab(bool on)
    {
        for (auto& [action, def] : modal_)
            KGlobalAccel::self()->setShortcut(action, on ? sequences(def->keys) : QList<QKeySequence>{},
                                              KGlobalAccel::NoAutoloading);
    }

    void onModal(const ModalKey& m)
    {
        if (!control_)
            return;
        idle_.start();
        if (!m.command) {
            setControl(false);
            return;
        }
        std::string reply;
        if (!sendControl(m.command, &reply, screenSocketPath())) {
            setControl(false); // rayneo-screen went away
            return;
        }
        if (m.leaveAfter)
            setControl(false);
    }

    QAction* toggle_ = nullptr;
    std::vector<std::pair<QAction*, const ModalKey*>> modal_;
    QTimer idle_;
    bool control_ = false;
};

} // namespace

int main(int argc, char** argv)
{
    // No windows: KGlobalAccel only needs D-Bus.
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))
        qputenv("QT_QPA_PLATFORM", "offscreen");
    QGuiApplication app(argc, argv);
    QGuiApplication::setApplicationName(QStringLiteral("rayneo-shortcuts"));
    QGuiApplication::setApplicationDisplayName(QStringLiteral("RayNeo AR Screens"));

    // One instance per session; rayneo-screen also checks this name to see if we run.
    if (!QDBusConnection::sessionBus().registerService(QStringLiteral("org.rayneolinux.Shortcuts"))) {
        std::fprintf(stderr, "rayneo-shortcuts is already running\n");
        return 0;
    }

    Shortcuts shortcuts;

    std::signal(SIGINT, [](int) { g_stop = 1; });
    std::signal(SIGTERM, [](int) { g_stop = 1; });
    QTimer stopCheck;
    QObject::connect(&stopCheck, &QTimer::timeout, &app, [&] {
        if (g_stop)
            app.quit();
    });
    stopCheck.start(200);

    const int rc = app.exec();
    shortcuts.releaseKeys(); // never leave plain keys grabbed
    return rc;
}
