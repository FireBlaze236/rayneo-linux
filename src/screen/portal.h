// xdg-desktop-portal ScreenCast session (KDE's portal on Plasma): asks the user what to
// show (a monitor, a window or a new virtual monitor), remembers the choice with a
// restore token, and hands out the PipeWire node to read.
#pragma once

#include <atomic>
#include <cstdint>
#include <string>

typedef struct _GDBusConnection GDBusConnection;
typedef struct _GVariant GVariant;

class ScreenCastPortal {
public:
    ~ScreenCastPortal() { close(); }

    // Ends the session; a virtual monitor it created disappears.
    void close();

    // Runs CreateSession / SelectSources / Start. With a restore token from an earlier run
    // the portal reuses that choice without asking.
    bool start(const std::string& restoreToken, std::string& error);

    // A wait for the user (the portal dialog) gives up once *flag turns true; wake the
    // waiting thread's main context after setting it.
    void setCancelFlag(const std::atomic<bool>* flag) { cancel_ = flag; }

    // PipeWire remote fd for the session (caller owns it), or -1.
    int openPipeWireRemote(std::string& error);

    uint32_t nodeId() const { return nodeId_; }
    int width() const { return width_; }
    int x() const { return x_; } // position in the desktop layout, if the portal reports it
    int y() const { return y_; }
    int height() const { return height_; }
    uint32_t sourceType() const { return sourceType_; } // 1 monitor, 2 window, 4 virtual
    const std::string& restoreToken() const { return restoreTokenOut_; }

private:
    bool request(const char* method, GVariant* args, const std::string& token, GVariant** results,
                 std::string& error);
    std::string newToken();

    GDBusConnection* bus_ = nullptr;
    std::string senderPath_;
    std::string session_;
    uint32_t nodeId_ = 0;
    int width_ = 0, height_ = 0;
    int x_ = -1, y_ = -1;
    uint32_t sourceType_ = 0;
    std::string restoreTokenOut_;
    const std::atomic<bool>* cancel_ = nullptr;
};
