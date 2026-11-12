#include "render/SketchImage.h"

#include "eval/Loops.h"

#include <QBuffer>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>

namespace rc::render {

QByteArray renderSketch(const std::vector<eval::EntityGeometry>& entities, const SketchImageOptions& opt) {
    QImage img(opt.width, opt.height, QImage::Format_ARGB32);
    img.fill(QColor("#FFFFFF"));
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);

    // Bounds of everything (and the sketch origin).
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    for (auto& e : entities) {
        auto pts = e.kind == EntityKind::Point ? std::vector<std::pair<double, double>>{{e.v[0], e.v[1]}}
                                               : eval::samplePolyline(e, 48);
        if (e.kind == EntityKind::Bezier)
            for (size_t i = 0; i + 1 < e.v.size(); i += 2) pts.push_back({e.v[i], e.v[i + 1]});
        for (auto [x, y] : pts) {
            x0 = std::min(x0, x); x1 = std::max(x1, x);
            y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
    }
    double w = std::max(x1 - x0, 1e-6), h = std::max(y1 - y0, 1e-6);
    double margin = 40;
    double titleSpace = opt.title.empty() ? 0 : 24;
    double scale = std::min((opt.width - 2 * margin) / w, (opt.height - 2 * margin - titleSpace) / h);
    double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    auto map = [&](double x, double y) {
        return QPointF(opt.width / 2.0 + (x - cx) * scale, (opt.height + titleSpace) / 2.0 - (y - cy) * scale);
    };

    // Axes through the sketch origin.
    p.setPen(QPen(QColor("#C8C8C8"), 1, Qt::DashLine));
    p.drawLine(QPointF(0, map(0, 0).y()), QPointF(opt.width, map(0, 0).y()));
    p.drawLine(QPointF(map(0, 0).x(), titleSpace), QPointF(map(0, 0).x(), opt.height));

    QFont font;
    font.setPixelSize(12);
    p.setFont(font);
    for (auto& e : entities) {
        bool hi = std::find(opt.highlight.begin(), opt.highlight.end(), e.name) != opt.highlight.end();
        QColor colour = hi ? QColor("#D03030") : e.construction ? QColor("#7090C0") : QColor("#202020");
        QPen pen(colour, hi ? 2.5 : 1.6);
        if (e.construction) pen.setStyle(Qt::DashLine);
        p.setPen(pen);
        QPointF labelAt;
        if (e.kind == EntityKind::Point) {
            p.setBrush(colour);
            QPointF c = map(e.v[0], e.v[1]);
            p.drawEllipse(c, 3, 3);
            p.setBrush(Qt::NoBrush);
            labelAt = c + QPointF(5, -5);
        } else {
            auto pts = eval::samplePolyline(e, 96);
            QPainterPath path;
            for (size_t i = 0; i < pts.size(); ++i) {
                QPointF q = map(pts[i].first, pts[i].second);
                if (i == 0) path.moveTo(q);
                else path.lineTo(q);
            }
            p.drawPath(path);
            labelAt = map(pts[pts.size() / 2].first, pts[pts.size() / 2].second) + QPointF(4, -4);
            if (e.kind == EntityKind::Bezier) {
                p.setPen(QPen(QColor("#A0A0A0"), 1, Qt::DotLine));
                for (size_t i = 0; i + 3 < e.v.size(); i += 2) p.drawLine(map(e.v[i], e.v[i + 1]), map(e.v[i + 2], e.v[i + 3]));
            }
            // direction arrow at the end of open curves
            if (e.kind != EntityKind::Circle && e.kind != EntityKind::Rectangle && pts.size() >= 2) {
                QPointF a = map(pts[pts.size() - 2].first, pts[pts.size() - 2].second), b = map(pts.back().first, pts.back().second);
                QLineF l(b, a);
                l.setLength(7);
                QLineF l1 = l, l2 = l;
                l1.setAngle(l.angle() + 25);
                l2.setAngle(l.angle() - 25);
                p.setPen(QPen(colour, 1.4));
                p.drawLine(l1);
                p.drawLine(l2);
            }
        }
        if (opt.labels) {
            p.setPen(colour);
            p.drawText(labelAt, QString::fromStdString(e.name));
        }
    }
    // Scale bar.
    double target = 80.0 / scale;
    double magnitude = std::pow(10.0, std::floor(std::log10(target)));
    double bar = magnitude;
    for (double m : {1.0, 2.0, 5.0})
        if (m * magnitude <= target) bar = m * magnitude;
    p.setPen(QPen(QColor("#404040"), 2));
    QPointF s(16, opt.height - 16);
    p.drawLine(s, s + QPointF(bar * scale, 0));
    p.drawText(s + QPointF(0, -6), QString::number(bar) + " mm");
    if (!opt.title.empty()) {
        QFont tf = font;
        tf.setBold(true);
        p.setFont(tf);
        p.setPen(QColor("#202020"));
        p.drawText(QRectF(8, 4, opt.width - 16, 20), Qt::AlignLeft | Qt::AlignVCenter, QString::fromStdString(opt.title));
    }
    p.end();
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    return bytes;
}

} // namespace rc::render
