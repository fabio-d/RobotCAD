#include "app/HelpWindow.h"

#include "script/Session.h"

#include <QHBoxLayout>
#include <QRegularExpression>
#include <QSplitter>
#include <QVBoxLayout>

namespace rc::app {

namespace {

const char* kOverview = "overview";

QString topicText(const QString& topic) {
    if (topic == kOverview)
        return "# overview\nWhat an AI model is told when it connects (the MCP server's instructions).\n\n"
               // [TERM-3] The caution on "part", early in the UI help.
               "**A Component is not a part.** A Component is a reusable definition, like a class; a *part* is one "
               "body in a material layer, a real manufactured piece. The design is written by an AI model through "
               "MCP; this window is for watching, inspecting and checking it.\n\n---\n\n" +
               QString::fromStdString(script::Session::serverInstructions());
    return QString::fromStdString(script::Session::guide(topic.toStdString()));
}

// Guides refer to each other as get_guide("x"): make those links.
QString linked(QString md) {
    static const QRegularExpression re(R"(get_guide\(\"([a-z_]+)\"\))");
    md.replace(re, "[get_guide(\"\\1\")](guide:\\1)");
    return md;
}

} // namespace

HelpWindow::HelpWindow(QWidget* parent) : QDialog(parent) {
    setWindowTitle("RobotCAD - Documentation");
    resize(1000, 700);
    auto* split = new QSplitter;
    auto* left = new QWidget;
    auto* ll = new QVBoxLayout(left);
    ll->setContentsMargins(0, 0, 0, 0);
    search_ = new QLineEdit;
    search_->setPlaceholderText("Search the documentation...");
    search_->setClearButtonEnabled(true);
    ll->addWidget(search_);
    topics_ = new QListWidget;
    topics_->addItem(kOverview);
    for (auto& t : script::Session::guideTopics()) topics_->addItem(QString::fromStdString(t));
    for (int i = 0; i < topics_->count(); ++i) topics_->item(i)->setToolTip(topicText(topics_->item(i)->text()).section('\n', 1, 1));
    ll->addWidget(topics_);
    split->addWidget(left);
    text_ = new QTextBrowser;
    text_->setOpenLinks(false);
    split->addWidget(text_);
    split->setStretchFactor(1, 3);
    split->setSizes({220, 780});
    auto* l = new QHBoxLayout(this);
    l->addWidget(split);
    connect(topics_, &QListWidget::currentTextChanged, this, [this](const QString& t) {
        if (t.isEmpty()) return;
        text_->setMarkdown(linked(topicText(t)));
        if (!search_->text().isEmpty()) text_->find(search_->text());
    });
    connect(text_, &QTextBrowser::anchorClicked, this, [this](const QUrl& u) {
        if (u.scheme() == "guide") showTopic(u.path());
    });
    connect(search_, &QLineEdit::textChanged, this, &HelpWindow::filter);
    showTopic(kOverview);
}

void HelpWindow::showTopic(const QString& topic) {
    QString t = topic.isEmpty() ? QString(kOverview) : topic;
    for (int i = 0; i < topics_->count(); ++i)
        if (topics_->item(i)->text() == t) {
            topics_->item(i)->setHidden(false);
            topics_->setCurrentRow(i);
            return;
        }
}

// Topics whose name or text contain the search words (all of them, any case).
void HelpWindow::filter(const QString& text) {
    const QStringList words = text.split(' ', Qt::SkipEmptyParts);
    for (int i = 0; i < topics_->count(); ++i) {
        auto* it = topics_->item(i);
        QString body = it->text() + "\n" + topicText(it->text());
        bool all = true;
        for (auto& w : words) all = all && body.contains(w, Qt::CaseInsensitive);
        it->setHidden(!all);
    }
    if (topics_->currentItem() && topics_->currentItem()->isHidden())
        for (int i = 0; i < topics_->count(); ++i)
            if (!topics_->item(i)->isHidden()) { topics_->setCurrentRow(i); break; }
    if (!words.isEmpty()) {
        text_->moveCursor(QTextCursor::Start);
        text_->find(words.first());
    }
}

QStringList HelpWindow::visibleTopics() const {
    QStringList out;
    for (int i = 0; i < topics_->count(); ++i)
        if (!topics_->item(i)->isHidden()) out << topics_->item(i)->text();
    return out;
}

} // namespace rc::app
