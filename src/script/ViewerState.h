// [Q-6, POSE-7] What the user's window shows: the open Component and the joint
// values they set with the sliders. View state, never part of the design. The
// window writes it (GUI thread); scripts read it (worker threads).
#pragma once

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

inline std::mutex& viewerStateMutex() {
    static std::mutex m;
    return m;
}
inline ViewerState& viewerStateStorage() {
    static ViewerState s;
    return s;
}
inline void setViewerState(const ViewerState& s) {
    std::lock_guard l(viewerStateMutex());
    viewerStateStorage() = s;
}
inline ViewerState viewerState() {
    std::lock_guard l(viewerStateMutex());
    return viewerStateStorage();
}

} // namespace rc::script
