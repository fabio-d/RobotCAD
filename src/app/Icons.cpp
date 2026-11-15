#include "app/Icons.h"
#include <cmath>

#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <functional>
#include <map>

namespace rc::app::icons {

namespace {

// Drawn on a 16 x 16 canvas, rendered at 1x and 2x so it stays sharp on HiDPI screens.
QIcon draw(const std::function<void(QPainter&)>& paint) {
    QIcon icon;
    for (int scale : {1, 2}) {
        QPixmap pm(16 * scale, 16 * scale);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.scale(scale, scale);
        paint(p);
        p.end();
        pm.setDevicePixelRatio(scale);
        icon.addPixmap(pm);
    }
    return icon;
}

QPen pen(const QColor& c, double w = 1.2) { return QPen(c, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin); }

// An isometric block: top, left and right faces.
void block(QPainter& p, const QColor& base, double x = 2, double y = 2, double s = 12) {
    const double h = s / 4;
    QPointF top[] = {{x + s / 2, y}, {x + s, y + h}, {x + s / 2, y + 2 * h}, {x, y + h}};
    QPointF left[] = {{x, y + h}, {x + s / 2, y + 2 * h}, {x + s / 2, y + s}, {x, y + s - h}};
    QPointF right[] = {{x + s / 2, y + 2 * h}, {x + s, y + h}, {x + s, y + s - h}, {x + s / 2, y + s}};
    p.setPen(pen(base.darker(170), 0.9));
    p.setBrush(base.lighter(130));
    p.drawPolygon(top, 4);
    p.setBrush(base);
    p.drawPolygon(left, 4);
    p.setBrush(base.darker(125));
    p.drawPolygon(right, 4);
}

// The mirror mark: two triangles facing each other across a dashed line, bottom right.
void mirrorBadge(QPainter& p) {
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 255, 255, 230));
    p.drawRoundedRect(QRectF(7.5, 9, 8.5, 7), 1.5, 1.5);
    p.setBrush(QColor("#C03030"));
    p.drawPolygon(QPolygonF({QPointF(8.5, 12.5), QPointF(11, 10.2), QPointF(11, 14.8)}));
    p.drawPolygon(QPolygonF({QPointF(15, 12.5), QPointF(12.6, 10.2), QPointF(12.6, 14.8)}));
    QPen d = pen(QColor("#303030"), 0.7);
    d.setDashPattern({1.2, 1.0});
    p.setPen(d);
    p.drawLine(QPointF(11.8, 9.5), QPointF(11.8, 15.5));
}

// The parameter tag on a template Component.
void tag(QPainter& p) {
    p.setPen(pen(QColor("#6A4A00"), 0.8));
    p.setBrush(QColor("#F2C230"));
    p.drawPolygon(QPolygonF({QPointF(9, 10), QPointF(13, 10), QPointF(15.5, 12.5), QPointF(13, 15), QPointF(9, 15)}));
    p.setBrush(QColor("#6A4A00"));
    p.drawEllipse(QPointF(10.6, 12.5), 0.8, 0.8);
}

} // namespace

QIcon component(bool isTemplate) {
    return draw([isTemplate](QPainter& p) {
        block(p, isTemplate ? QColor("#8A62C8") : QColor("#3A7BD0"), 1, 1, 13);
        if (isTemplate) tag(p);
    });
}

QIcon component(bool isTemplate, const std::string& supply, const std::string& process, bool product) {
    return draw([=](QPainter& p) {
        block(p, isTemplate ? QColor("#8A62C8") : QColor("#3A7BD0"), 1, 1, 13);
        if (isTemplate) tag(p);
        // The badge plate, bottom left.
        auto plate = [&] {
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255, 255, 255, 235));
            p.drawRoundedRect(QRectF(0, 8.5, 8, 7.5), 1.5, 1.5);
        };
        const QColor ink("#202020");
        if (supply.empty()) {   // undeclared: a red mark
            p.setPen(Qt::NoPen);
            p.setBrush(QColor("#D02020"));
            p.drawEllipse(QRectF(0.5, 9, 7, 7));
            p.setPen(pen(Qt::white, 1.3));
            p.drawLine(QPointF(4, 10.5), QPointF(4, 13));
            p.drawPoint(QPointF(4, 14.6));
        } else if (supply == "purchased") {   // a shopping cart
            plate();
            p.setPen(pen(ink, 0.9));
            p.setBrush(Qt::NoBrush);
            p.drawPolyline(QPolygonF({QPointF(0.8, 10), QPointF(2, 10), QPointF(3, 13.2), QPointF(6.8, 13.2), QPointF(7.4, 11), QPointF(2.4, 11)}));
            p.setBrush(ink);
            p.drawEllipse(QPointF(3.4, 14.8), 0.7, 0.7);
            p.drawEllipse(QPointF(6.2, 14.8), 0.7, 0.7);
        } else if (supply == "manufactured") {
            plate();
            p.setPen(pen(ink, 0.9));
            if (process == "fdm") {   // a nozzle over the bed
                p.setBrush(QColor("#E07020"));
                p.drawPolygon(QPolygonF({QPointF(2, 9.5), QPointF(6, 9.5), QPointF(4, 12.6)}));
                p.drawLine(QPointF(1, 14.8), QPointF(7, 14.8));
            } else if (process == "resin") {   // a drop
                p.setBrush(QColor("#2E9E8F"));
                QPainterPath d;
                d.moveTo(4, 9.3);
                d.cubicTo(6.8, 12.4, 6.6, 15.4, 4, 15.4);
                d.cubicTo(1.4, 15.4, 1.2, 12.4, 4, 9.3);
                p.drawPath(d);
            } else if (process == "laser") {   // a beam onto a sheet
                p.setPen(pen(QColor("#D02020"), 1.1));
                p.drawLine(QPointF(4, 9.2), QPointF(4, 13.6));
                p.setPen(pen(ink, 0.9));
                p.drawLine(QPointF(1, 14.6), QPointF(7, 14.6));
            } else if (process == "cnc") {   // a cutter
                p.setBrush(QColor("#808890"));
                p.drawRect(QRectF(2.8, 9.2, 2.4, 3.2));
                p.drawPolygon(QPolygonF({QPointF(2.8, 12.4), QPointF(5.2, 12.4), QPointF(4, 15.3)}));
            } else {   // other: a dot
                p.setBrush(ink);
                p.drawEllipse(QPointF(4, 12.3), 1.6, 1.6);
            }
        }
        if (product) {   // a star, top right
            p.setPen(pen(QColor("#7A5A00"), 0.6));
            p.setBrush(QColor("#F5C518"));
            QPolygonF star;
            for (int i = 0; i < 10; ++i) {
                const double r = i % 2 ? 1.6 : 3.6, a = -M_PI / 2 + i * M_PI / 5;
                star << QPointF(12.2 + r * std::cos(a), 3.8 + r * std::sin(a));
            }
            p.drawPolygon(star);
        }
    });
}

QIcon instance(bool isTemplate, bool mirrored) {
    return draw([isTemplate, mirrored](QPainter& p) {
        block(p, isTemplate ? QColor("#A98AD8") : QColor("#6C9EE0"), 1.5, 1.5, 12);
        if (isTemplate && !mirrored) tag(p);
        if (mirrored) mirrorBadge(p);
    });
}

QIcon material(const QColor& colour) {
    return draw([colour](QPainter& p) {
        // A sample tile of the material, in its colour.
        p.setPen(pen(colour.darker(180), 0.9));
        p.setBrush(colour);
        p.drawRoundedRect(QRectF(2, 2, 12, 12), 2.5, 2.5);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 110));
        p.drawEllipse(QRectF(4, 3.5, 5, 3));
    });
}

QIcon unknownFile() {
    return draw([](QPainter& p) {
        p.setPen(pen(QColor("#806020"), 1));
        p.setBrush(QColor("#FFF4D0"));
        p.drawPolygon(QPolygonF({QPointF(3, 1.5), QPointF(10, 1.5), QPointF(13, 4.5), QPointF(13, 14.5), QPointF(3, 14.5)}));
        QFont f;
        f.setPixelSize(9);
        f.setBold(true);
        p.setFont(f);
        p.drawText(QRectF(3, 4, 10, 10), Qt::AlignCenter, "?");
    });
}

QIcon kind(const std::string& k) {
    static std::map<std::string, QIcon> cache;
    if (auto it = cache.find(k); it != cache.end()) return it->second;
    QIcon icon;
    if (k == "instance") {
        icon = instance(false, false);
    } else if (k == "material") {
        // A material layer: a solid part.
        icon = draw([](QPainter& p) { block(p, QColor("#8FA8C8"), 2, 2, 12); });
    } else if (k == "construction") {
        // A construction layer: a dashed, see-through volume.
        icon = draw([](QPainter& p) {
            QPen d = pen(QColor("#4A68D8"), 1.1);
            d.setDashPattern({2, 1.5});
            p.setPen(d);
            p.setBrush(QColor(80, 110, 220, 40));
            p.drawPolygon(QPolygonF({QPointF(8, 2), QPointF(14, 5), QPointF(14, 11), QPointF(8, 14), QPointF(2, 11), QPointF(2, 5)}));
            p.drawLine(QPointF(2, 5), QPointF(8, 8));
            p.drawLine(QPointF(14, 5), QPointF(8, 8));
            p.drawLine(QPointF(8, 8), QPointF(8, 14));
        });
    } else if (k == "anchor") {
        // A frame: red X, green Y, blue Z.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor(210, 40, 40), 1.8));
            p.drawLine(QPointF(4, 12), QPointF(14, 12));
            p.setPen(pen(QColor(40, 160, 40), 1.8));
            p.drawLine(QPointF(4, 12), QPointF(10, 6.5));
            p.setPen(pen(QColor(40, 70, 220), 1.8));
            p.drawLine(QPointF(4, 12), QPointF(4, 1.5));
            p.setPen(Qt::NoPen);
            p.setBrush(QColor("#202020"));
            p.drawEllipse(QPointF(4, 12), 1.6, 1.6);
        });
    } else if (k == "sketch") {
        // A profile on a sheet: a line and an arc.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#B0B0B0"), 0.8));
            p.setBrush(QColor("#FAFAF4"));
            p.drawPolygon(QPolygonF({QPointF(1, 12), QPointF(5, 3), QPointF(15, 3), QPointF(11, 12)}));
            QPainterPath path(QPointF(3.5, 10.5));
            path.lineTo(QPointF(9, 10.5));
            path.quadTo(QPointF(14, 9), QPointF(11.5, 4.5));
            path.lineTo(QPointF(6, 4.5));
            p.setPen(pen(QColor("#C06A10"), 1.5));
            p.setBrush(Qt::NoBrush);
            p.drawPath(path);
        });
    } else if (k == "query") {
        // A query anchor: a magnifier over a face.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#909090"), 0.8));
            p.setBrush(QColor("#E4E8F0"));
            p.drawRect(QRectF(1.5, 6, 9, 8));
            p.setPen(pen(QColor("#A04090"), 1.6));
            p.setBrush(QColor(255, 255, 255, 170));
            p.drawEllipse(QPointF(9, 6.5), 4, 4);
            p.drawLine(QPointF(12, 9.5), QPointF(15, 13));
        });
    } else if (k == "parameter") {
        // A parameter: a slider with its knob, a value chosen per instance.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#8050C0"), 1.6));
            p.drawLine(QPointF(2, 8), QPointF(14, 8));
            p.setPen(pen(QColor("#4A2A80"), 1));
            p.setBrush(QColor("#F2C230"));
            p.drawRoundedRect(QRectF(8, 4, 4, 8), 1.2, 1.2);
        });
    } else if (k == "dimension") {
        // A dimension: a measure line with arrows between two extension lines.
        icon = draw([](QPainter& p) {
            QPen e = pen(QColor("#2E8B57"), 1.1);
            p.setPen(e);
            p.drawLine(QPointF(2, 3), QPointF(2, 13));
            p.drawLine(QPointF(14, 3), QPointF(14, 13));
            p.drawLine(QPointF(3, 8), QPointF(13, 8));
            p.setBrush(QColor("#2E8B57"));
            p.drawPolygon(QPolygonF({QPointF(2.6, 8), QPointF(5.6, 6.3), QPointF(5.6, 9.7)}));
            p.drawPolygon(QPolygonF({QPointF(13.4, 8), QPointF(10.4, 6.3), QPointF(10.4, 9.7)}));
        });
    } else if (k == "feature") {
        // A feature: a profile pulled up into a solid (an arrow on a block).
        icon = draw([](QPainter& p) {
            block(p, QColor("#D8A83A"), 1, 4, 11);
            p.setPen(pen(QColor("#5A3A00"), 1.4));
            p.drawLine(QPointF(13.5, 14), QPointF(13.5, 2.5));
            p.setBrush(QColor("#5A3A00"));
            p.drawPolygon(QPolygonF({QPointF(13.5, 1), QPointF(11.5, 4), QPointF(15.5, 4)}));
        });
    } else if (k == "modifier") {
        // A modifier: a block with a round bite cut out of it.
        icon = draw([](QPainter& p) {
            QPainterPath solid;
            solid.addRoundedRect(QRectF(1.5, 3, 13, 11), 1.5, 1.5);
            QPainterPath bite;
            bite.addEllipse(QPointF(12, 4.5), 5, 5);
            p.setPen(pen(QColor("#802828"), 0.9));
            p.setBrush(QColor("#D06060"));
            p.drawPath(solid.subtracted(bite));
            QPen d = pen(QColor("#802828"), 0.8);
            d.setDashPattern({1.5, 1.2});
            p.setPen(d);
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(QPointF(12, 4.5), 5, 5);
        });
    } else if (k == "constraint") {
        // A constraint or a mate: two parts held by a link.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#505050"), 1.5));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(QRectF(1.5, 5, 7, 6), 3, 3);
            p.drawRoundedRect(QRectF(7.5, 5, 7, 6), 3, 3);
        });
    } else if (k == "check") {
        // A declared check: a tick in a circle.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#207070"), 1.2));
            p.setBrush(QColor("#D8F0EC"));
            p.drawEllipse(QPointF(8, 8), 6.5, 6.5);
            p.setPen(pen(QColor("#207070"), 1.8));
            p.drawPolyline(QPolygonF({QPointF(4.8, 8.2), QPointF(7.2, 10.6), QPointF(11.4, 5.4)}));
        });
    } else if (k == "joint") {
        // A joint: two links turning about a pin, with the arrow of the motion.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#707070"), 2.6));
            p.drawLine(QPointF(2, 13), QPointF(7, 9));
            p.setPen(pen(QColor("#C05010"), 2.6));
            p.drawLine(QPointF(7, 9), QPointF(13, 4));
            p.setPen(pen(QColor("#202020"), 1));
            p.setBrush(Qt::white);
            p.drawEllipse(QPointF(7, 9), 2, 2);
            p.setPen(pen(QColor("#C05010"), 1));
            p.setBrush(Qt::NoBrush);
            p.drawArc(QRectF(5, 1.5, 10, 10), 10 * 16, 70 * 16);
        });
    } else if (k == "pose") {
        // A pose: an arm held in one position, with a flag.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#4060A0"), 2.2));
            p.drawPolyline(QPolygonF({QPointF(2, 14), QPointF(6, 8), QPointF(11, 10)}));
            p.setPen(pen(QColor("#202020"), 1));
            p.drawLine(QPointF(11, 10), QPointF(11, 1.5));
            p.setPen(Qt::NoPen);
            p.setBrush(QColor("#E04040"));
            p.drawPolygon(QPolygonF({QPointF(11, 1.5), QPointF(15.5, 3.2), QPointF(11, 5)}));
        });
    } else if (k == "blueprint") {
        // A blueprint: a drawing on blue paper.
        icon = draw([](QPainter& p) {
            p.setPen(pen(QColor("#1C3E7A"), 0.9));
            p.setBrush(QColor("#2C5FB0"));
            p.drawRect(QRectF(1.5, 2.5, 13, 11));
            p.setPen(pen(QColor(255, 255, 255, 220), 0.9));
            p.drawRect(QRectF(4, 5, 5, 5));
            p.drawLine(QPointF(9, 7.5), QPointF(12.5, 7.5));
            p.drawEllipse(QPointF(6.5, 7.5), 1.2, 1.2);
        });
    }
    cache[k] = icon;
    return icon;
}

} // namespace rc::app::icons
