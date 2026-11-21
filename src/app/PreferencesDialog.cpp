#include "app/PreferencesDialog.h"

#include "slicer/Slicer.h"

#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QTabWidget>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace rc::app {

namespace {

QString qs(const std::string& s) { return QString::fromStdString(s); }

// One slicer's tab: the program, then its templates.
class SlicerPage : public QWidget {
public:
    SlicerPage(const slicer::Slicer& s, QWidget* parent) : QWidget(parent), s_(s) {
        auto* v = new QVBoxLayout(this);

        auto* prog = new QGroupBox("Program");
        auto* pf = new QVBoxLayout(prog);
        auto* row = new QHBoxLayout;
        path_ = new QLineEdit(qs(slicer::executableOverride(s.id())));
        path_->setObjectName("executable");
        const slicer::Command def = s.defaultCommand();
        path_->setPlaceholderText(def.empty() ? "Not found: give the path to " + qs(s.name()) + "'s executable"
                                              : "Empty: the default, " + qs(def.text()));
        path_->setToolTip("The executable to run " + qs(s.name()) + " with. Leave it empty for the default: found on "
                          "PATH, or its Flatpak.");
        row->addWidget(new QLabel("Executable:"));
        row->addWidget(path_, 1);
        auto* browse = new QPushButton("Browse...");
        row->addWidget(browse);
        auto* check = new QPushButton("Check");
        check->setToolTip("Run it once and show its version");
        row->addWidget(check);
        pf->addLayout(row);
        status_ = new QLabel;
        status_->setObjectName("status");
        status_->setWordWrap(true);
        status_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        pf->addWidget(status_);
        v->addWidget(prog);

        auto* tg = new QGroupBox("Templates");
        auto* tl = new QVBoxLayout(tg);
        auto* hint = new QLabel("Projects saved from " + qs(s.name()) + " (File > Save Project) with the printer, "
                                "filament and print settings to start from. A print group's first export uses one "
                                "(the default is preselected); so does Reset from template. They are copied here: "
                                "the original files can go.");
        hint->setWordWrap(true);
        hint->setStyleSheet("color: palette(placeholder-text)");
        tl->addWidget(hint);
        list_ = new QTreeWidget;
        list_->setObjectName("templates");
        list_->setHeaderLabels({"Name", "Printer", "Print", "Filament", "Infill", "Supports"});
        list_->setRootIsDecorated(false);
        list_->setSelectionMode(QAbstractItemView::SingleSelection);
        list_->setEditTriggers(QAbstractItemView::EditKeyPressed);
        list_->header()->setStretchLastSection(true);
        tl->addWidget(list_, 1);
        auto* buttons = new QHBoxLayout;
        auto* add = new QPushButton("Add...");
        add->setToolTip("Copy one or more " + qs(s.name()) + " projects in as templates");
        auto* rename = new QPushButton("Rename");
        auto* remove = new QPushButton("Remove");
        auto* makeDefault = new QPushButton("Set as default");
        rename_ = rename, remove_ = remove, default_ = makeDefault;
        for (auto* b : {add, rename, remove, makeDefault}) buttons->addWidget(b);
        buttons->addStretch();
        tl->addLayout(buttons);
        v->addWidget(tg, 1);

        connect(path_, &QLineEdit::editingFinished, this, [this] {
            slicer::setExecutableOverride(s_.id(), path_->text().trimmed().toStdString());
        });
        connect(browse, &QPushButton::clicked, this, [this] {
            const QString f = QFileDialog::getOpenFileName(this, s_.name().c_str() + QString(" executable"),
                                                           path_->text().isEmpty() ? "/usr/bin" : QFileInfo(path_->text()).absolutePath());
            if (f.isEmpty()) return;
            path_->setText(f);
            slicer::setExecutableOverride(s_.id(), f.toStdString());
        });
        connect(check, &QPushButton::clicked, this, [this] {
            slicer::setExecutableOverride(s_.id(), path_->text().trimmed().toStdString());
            const slicer::Command c = slicer::command(s_.id());
            std::string why;
            const std::string version = s_.probeVersion(c, why);
            status_->setText(version.empty() ? "<span style='color:#B00020'>" + qs(why).toHtmlEscaped() + "</span>"
                                             : qs(version).toHtmlEscaped() + " (" + qs(c.text()).toHtmlEscaped() + ")");
        });
        connect(add, &QPushButton::clicked, this, [this] {
            const QStringList files = QFileDialog::getOpenFileNames(this, "Add templates", QString(),
                                                                    qs(s_.name()) + " projects (*." + qs(s_.projectExtension()) + ")");
            QStringList problems;
            for (const QString& f : files) {
                std::string why;
                if (!slicer::addTemplate(s_.id(), f.toStdString(), "", why)) problems << qs(why);
            }
            reload();
            if (!problems.isEmpty()) QMessageBox::warning(this, "Add templates", problems.join("\n\n"));
        });
        connect(rename, &QPushButton::clicked, this, [this] {
            if (auto* it = list_->currentItem()) list_->editItem(it, 0);
        });
        connect(list_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* it, int column) {
            if (column != 0 || reloading_) return;
            const std::string from = it->data(0, Qt::UserRole).toString().toStdString();
            const std::string to = it->text(0).trimmed().toStdString();
            std::string why;
            if (to != from && !slicer::renameTemplate(s_.id(), from, to, why))
                QMessageBox::warning(this, "Rename template", qs(why));
            reload(to);
        });
        connect(remove, &QPushButton::clicked, this, [this] {
            auto* it = list_->currentItem();
            if (!it) return;
            const QString name = it->data(0, Qt::UserRole).toString();
            if (QMessageBox::question(this, "Remove template", "Remove the template \"" + name + "\"?") != QMessageBox::Yes)
                return;
            std::string why;
            if (!slicer::removeTemplate(s_.id(), name.toStdString(), why)) QMessageBox::warning(this, "Remove template", qs(why));
            reload();
        });
        connect(makeDefault, &QPushButton::clicked, this, [this] {
            auto* it = list_->currentItem();
            if (!it) return;
            std::string why;
            const std::string name = it->data(0, Qt::UserRole).toString().toStdString();
            if (!slicer::setDefaultTemplate(s_.id(), name, why)) QMessageBox::warning(this, "Default template", qs(why));
            reload(name);
        });
        connect(list_, &QTreeWidget::currentItemChanged, this, [this] { updateButtons(); });
        reload();
    }

private:
    void reload(const std::string& select = {}) {
        reloading_ = true;
        const std::string keep = select.empty() && list_->currentItem()
                                     ? list_->currentItem()->data(0, Qt::UserRole).toString().toStdString()
                                     : select;
        list_->clear();
        QTreeWidgetItem* current = nullptr;
        for (auto& e : slicer::templates(s_.id())) {
            auto* it = new QTreeWidgetItem(list_);
            it->setFlags(it->flags() | Qt::ItemIsEditable);
            it->setText(0, qs(e.name));
            it->setData(0, Qt::UserRole, qs(e.name));
            std::string why;
            if (auto info = s_.templateInfo(e.file, why)) {
                it->setText(1, qs(info->printer));
                it->setText(2, qs(info->print));
                it->setText(3, qs(info->filament));
                it->setText(4, qs(info->infill));
                it->setText(5, qs(info->supports));
                QString tip = qs(e.file);
                if (!info->nozzle.empty()) tip += "\nNozzle " + qs(info->nozzle) + " mm";
                if (info->bed) tip += QString("\nBed %1 x %2 x %3 mm").arg((*info->bed)[0]).arg((*info->bed)[1]).arg((*info->bed)[2]);
                for (int c = 0; c < list_->columnCount(); ++c) it->setToolTip(c, tip);
            } else {
                it->setText(1, "unreadable: " + qs(why));
            }
            if (e.isDefault) {
                QFont f = it->font(0);
                f.setBold(true);
                for (int c = 0; c < list_->columnCount(); ++c) it->setFont(c, f);
                it->setToolTip(0, it->toolTip(0) + "\nThe default template");
                it->setText(0, qs(e.name));
            }
            if (e.name == keep) current = it;
        }
        for (int c = 0; c < list_->columnCount() - 1; ++c) list_->resizeColumnToContents(c);
        if (current) list_->setCurrentItem(current);
        reloading_ = false;
        updateButtons();
    }
    void updateButtons() {
        const bool any = list_->currentItem() != nullptr;
        rename_->setEnabled(any);
        remove_->setEnabled(any);
        default_->setEnabled(any);
    }

    const slicer::Slicer& s_;
    QLineEdit* path_ = nullptr;
    QLabel* status_ = nullptr;
    QTreeWidget* list_ = nullptr;
    QPushButton *rename_ = nullptr, *remove_ = nullptr, *default_ = nullptr;
    bool reloading_ = false;
};

} // namespace

PreferencesDialog::PreferencesDialog(QWidget* parent) : QDialog(parent) {
    setWindowTitle("Preferences");
    resize(820, 520);
    auto* v = new QVBoxLayout(this);
    tabs_ = new QTabWidget;
    for (const slicer::Slicer* s : slicer::slicers()) {
        auto* page = new SlicerPage(*s, tabs_);
        page->setObjectName(QString::fromStdString(s->id()));
        tabs_->addTab(page, QString::fromStdString(s->name()));
    }
    v->addWidget(tabs_, 1);
    auto* bb = new QDialogButtonBox(QDialogButtonBox::Close);
    connect(bb, &QDialogButtonBox::rejected, this, &QDialog::accept);
    v->addWidget(bb);
}

} // namespace rc::app
