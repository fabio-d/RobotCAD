// [Q-6, POSE-7] What the user's window shows: the open Component and the joint
// values they set with the sliders. View state, never part of the design. The
// window writes it (GUI thread); scripts read it (worker threads).
#pragma once

#include <atomic>
#include <map>
#include <mutex>
#include <string>

namespace rc::script {

struct ViewerState {
    std::string component;                      // the Component in the current tab ("" = none)
    std::string pose;                           // the named pose last applied ("" = sliders moved since)
    std::map<std::string, double> jointValues;  // canonical path -> internal value; empty = home
    bool xray = false;
};

// [Q-8] A script's request to show the user a Component at a pose ("look at this now"). Handed to
// the window when the script has succeeded (and an edit has been committed).
struct ShowRequest {
    std::string component;
    std::string pose;                           // the pose name, or "" for values
    std::map<std::string, double> jointValues;  // canonical path -> internal value (complete)
    std::string note;                           // why: shown to the user
};

inline std::mutex& viewerStateMutex() {
    static std::mutex m;
    return m;
}
inline ViewerState& viewerStateStorage() {
    static ViewerState s;
    return s;
}
// Set by the window when it can show poses [Q-8].
inline std::atomic<bool>& showHandlerFlag() {
    static std::atomic<bool> f{false};
    return f;
}
inline bool showHandlerInstalled() { return showHandlerFlag().load(); }

inline void setViewerState(const ViewerState& s) {
    std::lock_guard l(viewerStateMutex());
    viewerStateStorage() = s;
}
inline ViewerState viewerState() {
    std::lock_guard l(viewerStateMutex());
    return viewerStateStorage();
}

} // namespace rc::script
