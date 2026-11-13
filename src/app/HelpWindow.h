// [UI-H1] Online help: the built-in documentation (the instructions the model gets and every
// guide, the function reference included), browsable and searchable in the window.
#pragma once

#include <QDialog>
#include <QLineEdit>
#include <QListWidget>
#include <QTextBrowser>

namespace rc::app {

class HelpWindow : public QDialog {
    Q_OBJECT
public:
    explicit HelpWindow(QWidget* parent = nullptr);
    void showTopic(const QString& topic);   // "" = the overview
    QString currentText() const { return text_->toPlainText(); }
    QStringList visibleTopics() const;

private:
    void filter(const QString& text);
    QLineEdit* search_;
    QListWidget* topics_;
    QTextBrowser* text_;
};

} // namespace rc::app
