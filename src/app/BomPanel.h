// [BOM-*] The Bill of Materials tab: the stored BOM snapshot of a product root (PLAN_BOM.md, phase 3).
#pragma once

#include "script/Session.h"

#include <QWidget>

namespace rc::app {

class BomPanel : public QWidget {
    Q_OBJECT
public:
    explicit BomPanel(script::Session* session, QWidget* parent = nullptr);

private:
    script::Session* session_;
};

} // namespace rc::app
