// [PLAN-*] The Print Plan tab: groups of printed parts per product root, exported to 3MF (PLAN_BOM.md, phase 4).
#pragma once

#include "script/Session.h"

#include <QWidget>

namespace rc::app {

class PrintPlanPanel : public QWidget {
    Q_OBJECT
public:
    explicit PrintPlanPanel(script::Session* session, QWidget* parent = nullptr);

private:
    script::Session* session_;
};

} // namespace rc::app
