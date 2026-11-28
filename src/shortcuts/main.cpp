// rayneo-shortcuts: KDE global shortcuts for rayneo-screen.
//
// Always active (none of them takes a key you type in normal text):
//   Meta+Space        control mode on / off (starts rayneo-screen if it isn't running)
//   Meta+Ctrl+Home    reset the view: show all screens, stop following, recenter
//   Meta+Ctrl+N       add a virtual screen
//   Meta+Ctrl+H       hide / show all screens
//   Meta+Ctrl+F       screens follow your head / stay in space
//   Meta+Ctrl+Q       quit (glasses back to a normal monitor)
//
// Control mode grabs a few keys globally and acts on the screen you were looking at. The
// only letter is L, whose effect is harmless, so typing while it's on can't hide, close
// or quit anything:
//   Arrows        slide the screen along its wall     Enter    recenter (layout kept)
//   + / -         bigger / smaller                    0        default size
//   Ctrl+Left/Right   tilt all screens (roll relative to your head)
//   Tab           select the next screen
//   Shift+Left/Right  screen follows your head left-right (toggle)
//   Shift+Up/Down     screen follows your head up-down (toggle)
//   Shift+Enter   bring only this screen in front of you
//   L             turn all screens to face you ("look at")
//   Delete        close the screen
//   Esc           leave control mode
// It ends with Meta+Space, Esc, or 10 s without one of its keys. A message on the main
// monitor shows when it turns on and off.
//
// All shortcuts can be changed in System Settings > Keyboard > Shortcuts > RayNeo AR Screens.
#include <QAction>
#include <QDBusConnection>
#include <QDBusMessage>
#include <QDBusPendingCall>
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
    std::vector<QKeyCombination> keys;
    const char* command; // sent to rayneo-screen; nullptr = leave control mode
};

const std::vector<ModalKey> kModalKeys = {
    {"move-left", "Move screen left", {Qt::Key_Left}, "move left"},
    {"move-right", "Move screen right", {Qt::Key_Right}, "move right"},
    {"move-up", "Move screen up", {Qt::Key_Up}, "move up"},
    {"move-down", "Move screen down", {Qt::Key_Down}, "move down"},
    {"zoom-in", "Make screen bigger", {Qt::Key_Equal, Qt::Key_Plus}, "zoom in"},
    {"zoom-out", "Make screen smaller", {Qt::Key_Minus}, "zoom out"},
    {"zoom-reset", "Default screen size", {Qt::Key_0}, "zoom reset"},
    {"roll-left", "Tilt all screens counter-clockwise", {Qt::CTRL | Qt::Key_Left}, "roll left"},
    {"roll-right", "Tilt all screens clockwise", {Qt::CTRL | Qt::Key_Right}, "roll right"},
    {"lock-horizontal", "Screen follows head left-right (toggle)", {Qt::SHIFT | Qt::Key_Left, Qt::SHIFT | Qt::Key_Right}, "lock horizontal"},
    {"lock-vertical", "Screen follows head up-down (toggle)", {Qt::SHIFT | Qt::Key_Up, Qt::SHIFT | Qt::Key_Down}, "lock vertical"},
    {"recenter-selected", "Recenter: turn all screens so the selected one is in front", {Qt::Key_Return, Qt::Key_Enter}, "recenter selected"},
    {"center", "Bring only the selected screen in front of you", {Qt::SHIFT | Qt::Key_Return, Qt::SHIFT | Qt::Key_Enter}, "center"},
    {"face", "Turn all screens to face you", {Qt::Key_L}, "face all"}, // the one letter key
    {"next", "Select next screen", {Qt::Key_Tab}, "next"},
    {"remove", "Close the screen", {Qt::Key_Delete}, "remove"},
    {"leave", "Leave control mode", {Qt::Key_Escape}, nullptr},
};

struct GlobalKey {
    const char* id;
    const char* text;
    QKeyCombination key;
    const char* command;
    bool leaveControlFirst; // the action needs the keyboard back (dialog, quitting)
};

const std::vector<GlobalKey> kGlobalKeys = {
    {"view-reset", "Reset view (show, stop following, recenter)", Qt::META | Qt::CTRL | Qt::Key_Home, "reset", false},
    {"screen-add", "Add a virtual screen", Qt::META | Qt::CTRL | Qt::Key_N, "add", true},
    {"screens-hide", "Hide or show screens", Qt::META | Qt::CTRL | Qt::Key_H, "hide toggle", false},
    {"screens-follow", "Screens follow your head", Qt::META | Qt::CTRL | Qt::Key_F, "follow toggle", false},
    {"app-quit", "Quit AR screens", Qt::META | Qt::CTRL | Qt::Key_Q, "quit", true},
};

// Actions of earlier versions (plain-letter keys in control mode): removed from KDE.
const char* const kStaleActions[] = {"add", "follow", "hide", "quit", "recenter", "depth-farther", "depth-closer"};

QList<QKeySequence> sequences(const std::vector<QKeyCombination>& keys)
{
    QList<QKeySequence> out;
    for (QKeyCombination k : keys)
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

// Plasma's on-screen display (the bubble used for volume / brightness changes).
void osd(const QString& text)
{
    QDBusMessage m = QDBusMessage::createMethodCall(QStringLiteral("org.kde.plasmashell"), QStringLiteral("/org/kde/osdService"),
                                                    QStringLiteral("org.kde.osdService"), QStringLiteral("showText"));
    m << QStringLiteral("video-display") << text;
    QDBusConnection::sessionBus().asyncCall(m);
}

class Shortcuts : public QObject {
public:
    Shortcuts()
    {
        toggle_ = makeAction("control-mode", "Toggle screen control mode");
        bind(toggle_, QKeySequence(Qt::META | Qt::Key_Space));
        connect(toggle_, &QAction::triggered, this, [this] { setControl(!control_); });

        for (const GlobalKey& g : kGlobalKeys) {
            QAction* a = makeAction(g.id, g.text);
            bind(a, QKeySequence(g.key));
            connect(a, &QAction::triggered, this, [this, &g] { onGlobal(g); });
        }

        for (const ModalKey& m : kModalKeys) {
            QAction* a = makeAction(m.id, m.text);
            KGlobalAccel::self()->setShortcut(a, {}, KGlobalAccel::NoAutoloading); // only grabbed in control mode
            connect(a, &QAction::triggered, this, [this, &m] { onModal(m); });
            modal_.push_back({a, &m});
        }
        for (const char* id : kStaleActions) {
            QAction* stale = makeAction(id, id);
            KGlobalAccel::self()->removeAllShortcuts(stale);
            delete stale;
        }

        idle_.setSingleShot(true);
        idle_.setInterval(10000);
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

    // Default binding; a binding changed in System Settings wins.
    void bind(QAction* a, const QKeySequence& key)
    {
        KGlobalAccel::self()->setDefaultShortcut(a, {key});
        KGlobalAccel::self()->setShortcut(a, {key});
        const auto active = KGlobalAccel::self()->shortcut(a);
        std::fprintf(stderr, "%-12s %s\n", a->objectName().toUtf8().constData(),
                     active.isEmpty() ? "NO SHORTCUT (taken? set one in System Settings)"
                                      : active.first().toString().toUtf8().constData());
    }

    void setControl(bool on)
    {
        if (on == control_)
            return;
        if (on) {
            if (!sendControl("control on", nullptr, screenSocketPath())) {
                // Not running: start it; press the shortcut again once the screens are up.
                std::fprintf(stderr, "starting rayneo-screen\n");
                osd(QStringLiteral("Starting RayNeo AR Screens"));
                QProcess::startDetached(QString::fromStdString(screenBinary()), {});
                return;
            }
        }
        // Keys are released before anything else happens (e.g. a quit right after).
        control_ = on;
        grab(on);
        if (on) {
            idle_.start();
            osd(QStringLiteral("AR control mode: arrows move · +/− size · Ctrl+arrows tilt · Enter recenter · L face you · Esc done"));
        } else {
            idle_.stop();
            sendControl("control off", nullptr, screenSocketPath());
            osd(QStringLiteral("AR control mode off"));
        }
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
        if (reply.rfind("ok: ", 0) == 0) { // e.g. which axes a screen now follows
            while (!reply.empty() && reply.back() == '\n')
                reply.pop_back();
            osd(QString::fromStdString(reply.substr(4)));
        }
    }

    void onGlobal(const GlobalKey& g)
    {
        if (g.leaveControlFirst)
            setControl(false);
        std::string reply;
        if (!sendControl(g.command, &reply, screenSocketPath())) {
            osd(QStringLiteral("RayNeo AR Screens is not running"));
            return;
        }
        while (!reply.empty() && (reply.back() == '\n' || reply.back() == ' '))
            reply.pop_back();
        if (reply.rfind("ok: ", 0) == 0)
            reply = reply.substr(4);
        if (reply != "ok")
            osd(QString::fromStdString(reply));
    }

    QAction* toggle_ = nullptr;
    std::vector<std::pair<QAction*, const ModalKey*>> modal_;
    QTimer idle_;
    bool control_ = false;
};

} // namespace

int main(int argc, char** argv)
{
    // No windows: KGlobalAccel and the OSD only need D-Bus.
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
