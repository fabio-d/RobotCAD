#include "app/BomPanel.h"

#include <QLabel>
#include <QVBoxLayout>

namespace rc::app {

BomPanel::BomPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    l->addWidget(new QLabel("Bill of Materials"));
    l->addStretch();
}

} // namespace rc::app
