// [SLC-5] Edit > Preferences: global settings (not per project). One tab per slicer brand: how to launch it and
// its templates (project files the print plan's first export or a reset starts from).
#pragma once

#include <QDialog>

class QTabWidget;

namespace rc::app {

class PreferencesDialog : public QDialog {
    Q_OBJECT
public:
    explicit PreferencesDialog(QWidget* parent = nullptr);
    QTabWidget* tabs() const { return tabs_; }

private:
    QTabWidget* tabs_ = nullptr;
};

} // namespace rc::app
