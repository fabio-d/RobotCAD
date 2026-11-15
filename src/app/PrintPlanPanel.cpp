#include "app/PrintPlanPanel.h"

#include <QLabel>
#include <QVBoxLayout>

namespace rc::app {

PrintPlanPanel::PrintPlanPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    l->addWidget(new QLabel("Print Plan"));
    l->addStretch();
}

} // namespace rc::app
