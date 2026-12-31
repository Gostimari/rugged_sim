#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

/*
 * Workaround for a Unity 6000.0.32f1 Linux/XWayland startup race:
 * During gtk_main() before Application is constructed, KWin/XWayland delivers
 * an early root-window PropertyChange event (_NET_ACTIVE_WINDOW) to Unity's
 * PropertyChangeFilter, which calls Application::HandleEditorFocusChange(bool)
 * on a NULL Application* pointer (SIGSEGV at mov %sil, 0x60(%r14)).
 *
 * This tiny preload library (applied ONLY to the Unity Editor binary) ignores
 * GDK root-window event filters for the first UNITY_FOCUS_GUARD_SEC seconds
 * (default 10s), then forwards every event directly to the original filter.
 */

typedef int (*GdkFilterFunc)(void *xevent, void *event, void *data);
typedef void (*GdkAddFilterFn)(void *window, GdkFilterFunc func, void *data);
typedef void *(*GdkGetRootFn)(void);

#define MAX_GUARDED_FILTERS 16

typedef struct {
    GdkFilterFunc func;
    void *data;
    double start_sec;
    int active;
} FilterSlot;

static FilterSlot g_slots[MAX_GUARDED_FILTERS];
static int g_slot_count = 0;
static double g_guard_sec = -1.0;

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static double get_guard_sec(void) {
    if (g_guard_sec < 0.0) {
        const char *env = getenv("UNITY_FOCUS_GUARD_SEC");
        g_guard_sec = (env && *env) ? atof(env) : 10.0;
        if (g_guard_sec < 0.0) g_guard_sec = 0.0;
    }
    return g_guard_sec;
}

static int guarded_filter(void *xevent, void *event, void *wrapper_data) {
    FilterSlot *slot = (FilterSlot *)wrapper_data;
    if (!slot || !slot->func) {
        return 0; /* GDK_FILTER_CONTINUE */
    }
    if (slot->active) {
        double elapsed = now_sec() - slot->start_sec;
        if (elapsed < get_guard_sec()) {
            return 0; /* Defer early focus/property events until Application exists */
        }
        slot->active = 0;
    }
    return slot->func(xevent, event, slot->data);
}

void gdk_window_add_filter(void *window, GdkFilterFunc func, void *data) {
    static GdkAddFilterFn real_add_filter = NULL;
    static GdkGetRootFn real_get_root = NULL;

    if (!real_add_filter) {
        real_add_filter = (GdkAddFilterFn)dlsym(RTLD_NEXT, "gdk_window_add_filter");
    }
    if (!real_get_root) {
        real_get_root = (GdkGetRootFn)dlsym(RTLD_NEXT, "gdk_get_default_root_window");
    }
    if (!real_add_filter) {
        return;
    }

    void *root = real_get_root ? real_get_root() : NULL;
    int is_root = (window == NULL || (root != NULL && window == root));

    if (getenv("UNITY_FOCUS_GUARD_DEBUG")) {
        fprintf(stderr, "[unity_focus_guard] add_filter window=%p root=%p is_root=%d func=%p\n",
                window, root, is_root, (void *)func);
    }

    if (is_root && func != NULL && g_slot_count < MAX_GUARDED_FILTERS) {
        FilterSlot *slot = &g_slots[g_slot_count++];
        slot->func = func;
        slot->data = data;
        slot->start_sec = now_sec();
        slot->active = 1;
        real_add_filter(window, guarded_filter, slot);
        return;
    }

    real_add_filter(window, func, data);
}
