#include "screen/portal.h"

#include <atomic>
#include <cstdio>

#include <gio/gio.h>
#include <gio/gunixfdlist.h>
#include <unistd.h>

namespace {

constexpr const char* kPortalName = "org.freedesktop.portal.Desktop";
constexpr const char* kPortalPath = "/org/freedesktop/portal/desktop";
constexpr const char* kScreenCast = "org.freedesktop.portal.ScreenCast";

constexpr uint32_t kSourceMonitor = 1, kSourceWindow = 2, kSourceVirtual = 4;
constexpr uint32_t kCursorEmbedded = 2;
constexpr uint32_t kPersistUntilRevoked = 2;

struct Pending {
    bool done = false;
    uint32_t response = 2;
    GVariant* results = nullptr;
};

void onResponse(GDBusConnection*, const char*, const char*, const char*, const char*, GVariant* params,
                gpointer user)
{
    auto* p = static_cast<Pending*>(user);
    g_variant_get(params, "(u@a{sv})", &p->response, &p->results);
    p->done = true;
}

} // namespace

void ScreenCastPortal::close()
{
    if (bus_ && !session_.empty()) {
        g_dbus_connection_call_sync(bus_, kPortalName, session_.c_str(), "org.freedesktop.portal.Session", "Close",
                                    nullptr, nullptr, G_DBUS_CALL_FLAGS_NONE, 1000, nullptr, nullptr);
        session_.clear();
    }
    if (bus_)
        g_object_unref(bus_);
    bus_ = nullptr;
}

std::string ScreenCastPortal::newToken()
{
    // Unique across every session in this process, not just this one.
    static std::atomic<int> counter{0};
    return "rayneo_" + std::to_string(getpid()) + "_" + std::to_string(++counter);
}

bool ScreenCastPortal::request(const char* method, GVariant* args, const std::string& token, GVariant** results,
                               std::string& error)
{
    // Subscribe before calling so the Response can't slip past us.
    const std::string path = std::string(kPortalPath) + "/request/" + senderPath_ + "/" + token;
    Pending p;
    const guint sub = g_dbus_connection_signal_subscribe(bus_, kPortalName, "org.freedesktop.portal.Request",
                                                         "Response", path.c_str(), nullptr,
                                                         G_DBUS_SIGNAL_FLAGS_NONE, onResponse, &p, nullptr);
    GError* e = nullptr;
    GVariant* ret = g_dbus_connection_call_sync(bus_, kPortalName, kPortalPath, kScreenCast, method, args,
                                                G_VARIANT_TYPE("(o)"), G_DBUS_CALL_FLAGS_NONE, -1, nullptr, &e);
    if (!ret) {
        g_dbus_connection_signal_unsubscribe(bus_, sub);
        error = std::string(method) + ": " + e->message;
        g_error_free(e);
        return false;
    }
    g_variant_unref(ret);
    // The Response is dispatched to the context that was thread-default when subscribing,
    // so this also works on a worker thread with its own context.
    GMainContext* ctx = g_main_context_ref_thread_default();
    while (!p.done && !(cancel_ && cancel_->load()))
        g_main_context_iteration(ctx, TRUE); // the portal dialog may be open for a while
    g_main_context_unref(ctx);
    if (!p.done) {
        g_dbus_connection_signal_unsubscribe(bus_, sub);
        error = std::string(method) + ": abandoned";
        return false;
    }
    g_dbus_connection_signal_unsubscribe(bus_, sub);
    if (p.response != 0) {
        error = std::string(method) + (p.response == 1 ? ": cancelled in the dialog" : ": refused by the portal");
        if (p.results)
            g_variant_unref(p.results);
        return false;
    }
    *results = p.results;
    return true;
}

bool ScreenCastPortal::start(const std::string& restoreToken, std::string& error)
{
    GError* e = nullptr;
    bus_ = g_bus_get_sync(G_BUS_TYPE_SESSION, nullptr, &e);
    if (!bus_) {
        error = std::string("session bus: ") + e->message;
        g_error_free(e);
        return false;
    }
    // ":1.42" -> "1_42", the sender part of portal request object paths.
    std::string unique = g_dbus_connection_get_unique_name(bus_);
    for (char& c : unique)
        if (c == '.')
            c = '_';
    senderPath_ = unique.substr(1);

    GVariant* res = nullptr;
    {
        const std::string tok = newToken();
        GVariantBuilder b;
        g_variant_builder_init(&b, G_VARIANT_TYPE_VARDICT);
        g_variant_builder_add(&b, "{sv}", "handle_token", g_variant_new_string(tok.c_str()));
        g_variant_builder_add(&b, "{sv}", "session_handle_token", g_variant_new_string(newToken().c_str()));
        if (!request("CreateSession", g_variant_new("(a{sv})", &b), tok, &res, error))
            return false;
        const char* handle = nullptr;
        if (GVariant* v = g_variant_lookup_value(res, "session_handle", nullptr)) {
            handle = g_variant_get_string(v, nullptr); // 's' or 'o' depending on portal version
            session_ = handle;
            g_variant_unref(v);
        }
        g_variant_unref(res);
        if (session_.empty()) {
            error = "CreateSession: no session handle";
            return false;
        }
    }
    {
        const std::string tok = newToken();
        GVariantBuilder b;
        g_variant_builder_init(&b, G_VARIANT_TYPE_VARDICT);
        g_variant_builder_add(&b, "{sv}", "handle_token", g_variant_new_string(tok.c_str()));
        g_variant_builder_add(&b, "{sv}", "types", g_variant_new_uint32(kSourceMonitor | kSourceWindow | kSourceVirtual));
        g_variant_builder_add(&b, "{sv}", "multiple", g_variant_new_boolean(FALSE));
        g_variant_builder_add(&b, "{sv}", "cursor_mode", g_variant_new_uint32(kCursorEmbedded));
        g_variant_builder_add(&b, "{sv}", "persist_mode", g_variant_new_uint32(kPersistUntilRevoked));
        if (!restoreToken.empty())
            g_variant_builder_add(&b, "{sv}", "restore_token", g_variant_new_string(restoreToken.c_str()));
        if (!request("SelectSources", g_variant_new("(oa{sv})", session_.c_str(), &b), tok, &res, error))
            return false;
        g_variant_unref(res);
    }
    {
        const std::string tok = newToken();
        GVariantBuilder b;
        g_variant_builder_init(&b, G_VARIANT_TYPE_VARDICT);
        g_variant_builder_add(&b, "{sv}", "handle_token", g_variant_new_string(tok.c_str()));
        if (!request("Start", g_variant_new("(osa{sv})", session_.c_str(), "", &b), tok, &res, error))
            return false;
        GVariant* streams = g_variant_lookup_value(res, "streams", G_VARIANT_TYPE("a(ua{sv})"));
        if (streams) {
            GVariantIter it;
            g_variant_iter_init(&it, streams);
            guint32 node = 0;
            GVariant* props = nullptr;
            if (g_variant_iter_next(&it, "(u@a{sv})", &node, &props)) {
                nodeId_ = node;
                g_variant_lookup(props, "size", "(ii)", &width_, &height_);
                g_variant_lookup(props, "position", "(ii)", &x_, &y_);
                g_variant_lookup(props, "source_type", "u", &sourceType_);
                g_variant_unref(props);
            }
            g_variant_unref(streams);
        }
        const char* token = nullptr;
        if (g_variant_lookup(res, "restore_token", "&s", &token) && token)
            restoreTokenOut_ = token;
        g_variant_unref(res);
        if (nodeId_ == 0) {
            error = "Start: the portal returned no stream";
            return false;
        }
    }
    return true;
}

int ScreenCastPortal::openPipeWireRemote(std::string& error)
{
    GVariantBuilder b;
    g_variant_builder_init(&b, G_VARIANT_TYPE_VARDICT);
    GUnixFDList* fds = nullptr;
    GError* e = nullptr;
    GVariant* ret = g_dbus_connection_call_with_unix_fd_list_sync(
        bus_, kPortalName, kPortalPath, kScreenCast, "OpenPipeWireRemote", g_variant_new("(oa{sv})", session_.c_str(), &b),
        G_VARIANT_TYPE("(h)"), G_DBUS_CALL_FLAGS_NONE, -1, nullptr, &fds, nullptr, &e);
    if (!ret) {
        error = std::string("OpenPipeWireRemote: ") + e->message;
        g_error_free(e);
        return -1;
    }
    gint32 index = -1;
    g_variant_get(ret, "(h)", &index);
    g_variant_unref(ret);
    const int fd = g_unix_fd_list_get(fds, index, &e);
    g_object_unref(fds);
    if (fd < 0) {
        error = std::string("OpenPipeWireRemote fd: ") + e->message;
        g_error_free(e);
    }
    return fd;
}
