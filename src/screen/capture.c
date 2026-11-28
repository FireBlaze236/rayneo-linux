// PipeWire side of rayneo-screen. Written in C because the SPA pod builder macros rely on
// compound literals, which C++ rejects.
//
// Frames arrive as shared memory (MemFd / MemPtr). Each one is copied into a back buffer
// on the PipeWire thread, then swapped with the front buffer under a short lock, so the
// render thread only ever waits for a pointer swap.
#include "screen/capture.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <pipewire/pipewire.h>
#include <spa/param/video/format-utils.h>
#include <spa/utils/result.h>

struct rn_capture {
    struct pw_thread_loop* loop;
    struct pw_context* context;
    struct pw_core* core;
    struct spa_hook core_listener;
    struct pw_stream* stream;
    struct spa_hook stream_listener;
    struct spa_video_info_raw format;
    int have_format;

    pthread_mutex_t lock;
    uint8_t* front;
    size_t front_cap;
    int front_w, front_h;
    rn_pixel_order front_order;
    uint64_t serial;

    uint8_t* back; // PipeWire thread only
    size_t back_cap;

    volatile int failed;
    char error[160];
};

static void set_failed(struct rn_capture* c, const char* why)
{
    if (!c->failed) {
        snprintf(c->error, sizeof c->error, "%s", why);
        c->failed = 1;
        fprintf(stderr, "capture: %s\n", why);
    }
}

static void on_core_error(void* data, uint32_t id, int seq, int res, const char* message)
{
    (void)seq;
    struct rn_capture* c = data;
    if (id == PW_ID_CORE) {
        char buf[160];
        snprintf(buf, sizeof buf, "pipewire error %d: %s", res, message ? message : spa_strerror(res));
        set_failed(c, buf);
    }
}

static const struct pw_core_events core_events = {
    PW_VERSION_CORE_EVENTS,
    .error = on_core_error,
};

static void on_state_changed(void* data, enum pw_stream_state old, enum pw_stream_state state, const char* error)
{
    struct rn_capture* c = data;
    fprintf(stderr, "capture: stream %s\n", pw_stream_state_as_string(state));
    if (state == PW_STREAM_STATE_ERROR)
        set_failed(c, error ? error : "stream error");
    else if (state == PW_STREAM_STATE_UNCONNECTED && old != PW_STREAM_STATE_CONNECTING)
        set_failed(c, "stream ended");
}

static void on_param_changed(void* data, uint32_t id, const struct spa_pod* param)
{
    struct rn_capture* c = data;
    if (!param || id != SPA_PARAM_Format)
        return;
    uint32_t media_type, media_subtype;
    if (spa_format_parse(param, &media_type, &media_subtype) < 0 || media_type != SPA_MEDIA_TYPE_video ||
        media_subtype != SPA_MEDIA_SUBTYPE_raw)
        return;
    if (spa_format_video_raw_parse(param, &c->format) < 0)
        return;
    c->have_format = 1;
    fprintf(stderr, "capture: %ux%u, format %u\n", c->format.size.width, c->format.size.height, c->format.format);

    uint8_t buffer[1024];
    struct spa_pod_builder b = SPA_POD_BUILDER_INIT(buffer, sizeof buffer);
    const struct spa_pod* params[2];
    params[0] = spa_pod_builder_add_object(
        &b, SPA_TYPE_OBJECT_ParamBuffers, SPA_PARAM_Buffers,
        SPA_PARAM_BUFFERS_buffers, SPA_POD_CHOICE_RANGE_Int(4, 2, 16),
        SPA_PARAM_BUFFERS_blocks, SPA_POD_Int(1),
        SPA_PARAM_BUFFERS_dataType, SPA_POD_CHOICE_FLAGS_Int((1 << SPA_DATA_MemPtr) | (1 << SPA_DATA_MemFd)));
    params[1] = spa_pod_builder_add_object(
        &b, SPA_TYPE_OBJECT_ParamMeta, SPA_PARAM_Meta,
        SPA_PARAM_META_type, SPA_POD_Id(SPA_META_Header),
        SPA_PARAM_META_size, SPA_POD_Int(sizeof(struct spa_meta_header)));
    pw_stream_update_params(c->stream, params, 2);
}

static void on_process(void* data)
{
    struct rn_capture* c = data;
    struct pw_buffer *b = NULL, *next;
    // Only the newest frame matters.
    while ((next = pw_stream_dequeue_buffer(c->stream)) != NULL) {
        if (b)
            pw_stream_queue_buffer(c->stream, b);
        b = next;
    }
    if (!b)
        return;

    struct spa_buffer* buf = b->buffer;
    struct spa_meta_header* h = spa_buffer_find_meta_data(buf, SPA_META_Header, sizeof *h);
    struct spa_data* d = &buf->datas[0];
    if (!c->have_format || (h && (h->flags & SPA_META_HEADER_FLAG_CORRUPTED)) || !d->data || !d->chunk ||
        d->chunk->size == 0 || (d->chunk->flags & SPA_CHUNK_FLAG_CORRUPTED))
        goto done;

    const int w = (int)c->format.size.width, hgt = (int)c->format.size.height;
    const size_t row = (size_t)w * 4;
    const size_t stride = d->chunk->stride > 0 ? (size_t)d->chunk->stride : row;
    const size_t offset = d->chunk->offset % (d->maxsize ? d->maxsize : 1);
    if (w <= 0 || hgt <= 0 || offset + stride * (size_t)(hgt - 1) + row > d->maxsize)
        goto done;

    const size_t need = row * (size_t)hgt;
    if (c->back_cap < need) {
        uint8_t* nb = realloc(c->back, need);
        if (!nb)
            goto done;
        c->back = nb;
        c->back_cap = need;
    }
    const uint8_t* src = (const uint8_t*)d->data + offset;
    if (stride == row) {
        memcpy(c->back, src, need);
    } else {
        for (int y = 0; y < hgt; y++)
            memcpy(c->back + (size_t)y * row, src + (size_t)y * stride, row);
    }

    rn_pixel_order order = RN_PIXELS_BGRA;
    switch (c->format.format) {
    case SPA_VIDEO_FORMAT_RGBx:
    case SPA_VIDEO_FORMAT_RGBA:
        order = RN_PIXELS_RGBA;
        break;
    default:
        break;
    }

    pthread_mutex_lock(&c->lock);
    uint8_t* tmp = c->front;
    size_t tmp_cap = c->front_cap;
    c->front = c->back;
    c->front_cap = c->back_cap;
    c->back = tmp;
    c->back_cap = tmp_cap;
    c->front_w = w;
    c->front_h = hgt;
    c->front_order = order;
    c->serial++;
    pthread_mutex_unlock(&c->lock);

done:
    pw_stream_queue_buffer(c->stream, b);
}

static const struct pw_stream_events stream_events = {
    PW_VERSION_STREAM_EVENTS,
    .state_changed = on_state_changed,
    .param_changed = on_param_changed,
    .process = on_process,
};

rn_capture* rn_capture_start(int pipewire_fd, uint32_t node_id)
{
    pw_init(NULL, NULL);
    struct rn_capture* c = calloc(1, sizeof *c);
    if (!c)
        return NULL;
    pthread_mutex_init(&c->lock, NULL);
    c->loop = pw_thread_loop_new("rayneo-capture", NULL);
    c->context = pw_context_new(pw_thread_loop_get_loop(c->loop), NULL, 0);
    if (!c->loop || !c->context || pw_thread_loop_start(c->loop) < 0) {
        set_failed(c, "cannot start pipewire loop");
        return c;
    }

    pw_thread_loop_lock(c->loop);
    c->core = pw_context_connect_fd(c->context, pipewire_fd, NULL, 0);
    if (!c->core) {
        set_failed(c, "cannot connect to pipewire");
        pw_thread_loop_unlock(c->loop);
        return c;
    }
    pw_core_add_listener(c->core, &c->core_listener, &core_events, c);
    c->stream = pw_stream_new(c->core, "rayneo-screen",
                              pw_properties_new(PW_KEY_MEDIA_TYPE, "Video", PW_KEY_MEDIA_CATEGORY, "Capture",
                                                PW_KEY_MEDIA_ROLE, "Screen", NULL));
    pw_stream_add_listener(c->stream, &c->stream_listener, &stream_events, c);

    uint8_t buffer[1024];
    struct spa_pod_builder b = SPA_POD_BUILDER_INIT(buffer, sizeof buffer);
    const struct spa_pod* params[1];
    params[0] = spa_pod_builder_add_object(
        &b, SPA_TYPE_OBJECT_Format, SPA_PARAM_EnumFormat,
        SPA_FORMAT_mediaType, SPA_POD_Id(SPA_MEDIA_TYPE_video),
        SPA_FORMAT_mediaSubtype, SPA_POD_Id(SPA_MEDIA_SUBTYPE_raw),
        SPA_FORMAT_VIDEO_format,
        SPA_POD_CHOICE_ENUM_Id(5, SPA_VIDEO_FORMAT_BGRx, SPA_VIDEO_FORMAT_BGRx, SPA_VIDEO_FORMAT_BGRA,
                               SPA_VIDEO_FORMAT_RGBx, SPA_VIDEO_FORMAT_RGBA),
        SPA_FORMAT_VIDEO_size,
        SPA_POD_CHOICE_RANGE_Rectangle(&SPA_RECTANGLE(1920, 1080), &SPA_RECTANGLE(1, 1), &SPA_RECTANGLE(8192, 8192)),
        SPA_FORMAT_VIDEO_framerate,
        SPA_POD_CHOICE_RANGE_Fraction(&SPA_FRACTION(60, 1), &SPA_FRACTION(0, 1), &SPA_FRACTION(1000, 1)));
    if (pw_stream_connect(c->stream, PW_DIRECTION_INPUT, node_id,
                          PW_STREAM_FLAG_AUTOCONNECT | PW_STREAM_FLAG_MAP_BUFFERS, params, 1) < 0)
        set_failed(c, "cannot connect the stream");
    pw_thread_loop_unlock(c->loop);
    return c;
}

void rn_capture_stop(rn_capture* c)
{
    if (!c)
        return;
    if (c->loop) {
        pw_thread_loop_lock(c->loop);
        if (c->stream) {
            pw_stream_disconnect(c->stream);
            pw_stream_destroy(c->stream);
        }
        if (c->core)
            pw_core_disconnect(c->core);
        pw_thread_loop_unlock(c->loop);
        pw_thread_loop_stop(c->loop);
    }
    if (c->context)
        pw_context_destroy(c->context);
    if (c->loop)
        pw_thread_loop_destroy(c->loop);
    pthread_mutex_destroy(&c->lock);
    free(c->front);
    free(c->back);
    free(c);
}

const uint8_t* rn_capture_lock_frame(rn_capture* c, uint64_t* serial, int* width, int* height, rn_pixel_order* order)
{
    pthread_mutex_lock(&c->lock);
    if (!c->front || c->serial == *serial) {
        pthread_mutex_unlock(&c->lock);
        return NULL;
    }
    *serial = c->serial;
    *width = c->front_w;
    *height = c->front_h;
    *order = c->front_order;
    return c->front;
}

void rn_capture_unlock(rn_capture* c) { pthread_mutex_unlock(&c->lock); }

bool rn_capture_failed(rn_capture* c, const char** why)
{
    if (!c)
        return true;
    if (c->failed && why)
        *why = c->error;
    return c->failed != 0;
}
