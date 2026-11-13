#include "api/Convert.h"

#include "api/Registry.h"
#include "expr/Ast.h"
#include "expr/Semantics.h"

#include <QJSValueIterator>
#include "expr/Units.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>

namespace rc::api {

Rejection badArgument(script::CallContext& ctx, const std::string& message) {
    return reject("bad_argument", ctx.currentFunction + ": " + message,
                  "describe_api(\"" + ctx.currentFunction + "\") shows the arguments", "scripts");
}

bool isArrayLike(const QJSValue& v) {
    return v.isArray() || (v.isObject() && !v.isCallable() && v.property("length").isNumber());
}

QJSValue cloneObject(script::CallContext& ctx, const QJSValue& from) {
    QJSValue o = ctx.engine->newObject();
    if (from.isObject()) {
        QJSValue keys = ctx.engine->globalObject().property("Object").property("keys").call({from});
        int n = keys.property("length").toInt();
        for (int i = 0; i < n; ++i) {
            QString k = keys.property(quint32(i)).toString();
            o.setProperty(k, from.property(k));
        }
    }
    return o;
}

static std::string kindOf(const QJSValue& v) {
    if (v.isUndefined()) return "undefined";
    if (v.isNull()) return "null";
    if (v.isString()) return "a string";
    if (v.isNumber()) return "a number";
    if (v.isBool()) return "a boolean";
    if (v.isArray()) return "an array";
    if (v.isCallable()) return "a function";
    return "a {...} value";
}

std::string argString(script::CallContext& ctx, const Args& a, size_t i, const char* name) {
    if (i >= a.size() || a[i].isUndefined())
        throw badArgument(ctx, std::string("argument `") + name + "` is missing");
    if (!a[i].isString())
        throw badArgument(ctx, std::string("argument `") + name + "` must be a string, got " + kindOf(a[i]));
    return a[i].toString().toStdString();
}

std::optional<std::string> optArgString(script::CallContext& ctx, const Args& a, size_t i, const char* name) {
    if (i >= a.size() || a[i].isUndefined() || a[i].isNull()) return std::nullopt;
    return argString(ctx, a, i, name);
}

double argNumber(script::CallContext& ctx, const Args& a, size_t i, const char* name) {
    if (i >= a.size() || a[i].isUndefined())
        throw badArgument(ctx, std::string("argument `") + name + "` is missing");
    if (!a[i].isNumber())
        throw badArgument(ctx, std::string("argument `") + name + "` must be a number, got " + kindOf(a[i]));
    return a[i].toNumber();
}

QJSValue argObject(script::CallContext& ctx, const Args& a, size_t i, const char* name, bool optional) {
    if (i >= a.size() || a[i].isUndefined() || a[i].isNull()) {
        if (optional) return QJSValue();
        throw badArgument(ctx, std::string("argument `") + name + "` is missing");
    }
    if (!a[i].isObject() || a[i].isArray() || a[i].isCallable())
        throw badArgument(ctx, std::string("argument `") + name + "` must be a { ... } value, got " + kindOf(a[i]));
    // Keys the signature does not list are rejected: a misspelt option would otherwise be
    // ignored silently and the call would do something else than intended.
    if (const FunctionDef* f = Registry::instance().find(ctx.currentFunction); f && i < f->args.size()) {
        const std::string& type = f->args[i].type;
        std::vector<std::string> keys;
        bool open = false;   // "..." or an index signature accepts any key
        size_t l = type.find('{'), r = std::string::npos;
        if (l == 0) {   // the brace that closes the first one must end the type: no unions
            int d = 0;
            for (size_t k = 0; k < type.size(); ++k) {
                if (type[k] == '{') ++d;
                if (type[k] == '}' && --d == 0) { r = k; break; }
            }
            if (r != std::string::npos && type.find_first_not_of(" ", r + 1) != std::string::npos) r = std::string::npos;
        }
        if (l == 0 && r != std::string::npos) {
            // Split the outer braces' content at top-level commas; each part is "key?: type".
            std::vector<std::string> parts;
            std::string cur;
            int depth = 0;
            for (size_t k = l + 1; k < r; ++k) {
                char ch = type[k];
                if (ch == '{' || ch == '[' || ch == '(' || ch == '<') ++depth;
                if (ch == '}' || ch == ']' || ch == ')' || ch == '>') --depth;
                if (ch == ',' && depth == 0) { parts.push_back(cur); cur.clear(); }
                else cur += ch;
            }
            parts.push_back(cur);
            for (auto& part : parts) {
                if (part.find("...") != std::string::npos) open = true;
                auto colon = part.find(':');
                if (colon == std::string::npos) continue;
                std::string key = part.substr(0, colon);
                key.erase(std::remove_if(key.begin(), key.end(), [](char c) { return std::isspace((unsigned char)c) || c == '?'; }), key.end());
                if (key.empty() || key.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") != std::string::npos)
                    open = true;
                else keys.push_back(key);
            }
        }
        if (!keys.empty() && !open) {
            QJSValueIterator it(a[i]);
            while (it.hasNext()) {
                it.next();
                std::string k = it.name().toStdString();
                if (std::find(keys.begin(), keys.end(), k) != keys.end()) continue;
                std::string m = std::string("argument `") + name + "` has no key `" + k + "`";
                auto sug = expr::suggestNames(k, keys);
                if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
                std::string list;
                for (auto& x : keys) list += (list.empty() ? "" : ", ") + x;
                throw badArgument(ctx, m + " (keys: " + list + ")");
            }
        }
    }
    return a[i];
}

std::optional<std::string> field(const QJSValue& obj, const char* key) {
    if (!obj.isObject()) return std::nullopt;
    QJSValue v = obj.property(QLatin1String(key));
    if (v.isUndefined() || v.isNull()) return std::nullopt;
    return v.toString().toStdString();
}

std::optional<double> numberField(const QJSValue& obj, const char* key) {
    if (!obj.isObject()) return std::nullopt;
    QJSValue v = obj.property(QLatin1String(key));
    if (!v.isNumber()) return std::nullopt;
    return v.toNumber();
}

bool boolField(const QJSValue& obj, const char* key, bool def) {
    if (!obj.isObject()) return def;
    QJSValue v = obj.property(QLatin1String(key));
    if (v.isUndefined() || v.isNull()) return def;
    return v.toBool();
}

std::vector<std::string> stringListField(script::CallContext& ctx, const QJSValue& obj, const char* key) {
    std::vector<std::string> out;
    if (!obj.isObject()) return out;
    QJSValue v = obj.property(QLatin1String(key));
    if (v.isUndefined() || v.isNull()) return out;
    if (v.isString()) return {v.toString().toStdString()};
    if (!isArrayLike(v)) throw badArgument(ctx, std::string("`") + key + "` must be an array of strings");
    int n = v.property("length").toInt();
    for (int i = 0; i < n; ++i) out.push_back(v.property(quint32(i)).toString().toStdString());
    return out;
}

std::string valueText(script::CallContext& ctx, const QJSValue& v, const char* defaultUnit, const char* what) {
    if (v.isNumber()) return expr::formatNumber(v.toNumber()) + defaultUnit;
    if (v.isString()) return v.toString().toStdString();
    throw badArgument(ctx, std::string(what) + " must be a number or an expression string, got " + kindOf(v));
}

double numberIn(script::CallContext& ctx, const QJSValue& v, const std::string& unit, const char* what) {
    auto u = expr::parseUnitSpec(unit);
    double f = u ? u->factor : 1.0;
    if (v.isNumber()) return v.toNumber() * f;
    if (v.isString()) {
        auto r = expr::parse(v.toString().toStdString());
        if (r.ok() && r.statement->kind == expr::Statement::Kind::Expression) {
            auto n = r.statement->lhs;
            double sign = 1;
            if (n->kind == expr::NodeKind::Unary && n->unop == expr::UnOp::Neg) { sign = -1; n = n->args[0]; }
            if (n->kind == expr::NodeKind::Number) {
                auto lu = expr::lookupUnit(n->unit);
                if (!lu) throw badArgument(ctx, std::string(what) + ": unknown unit `" + n->unit + "`");
                if (u && lu->dim != u->dim && !n->unit.empty())
                    throw badArgument(ctx, std::string(what) + ": `" + v.toString().toStdString() + "` is " +
                                               expr::dimName(lu->dim) + " but " + unit + " is needed");
                return sign * n->number * (n->unit.empty() ? f : lu->factor);
            }
        }
        throw badArgument(ctx, std::string(what) + " must be a number with a unit such as \"3mm\", got `" +
                                   v.toString().toStdString() + "`");
    }
    throw badArgument(ctx, std::string(what) + " must be a number, got " + kindOf(v));
}

QVariantMap toVariant(const Problem& p) {
    QVariantMap m;
    m["severity"] = severityName(p.severity);
    m["code"] = QString::fromStdString(p.code);
    m["message"] = QString::fromStdString(p.message);
    if (!p.members.empty()) m["members"] = toVariant(p.members);
    if (!p.hint.empty()) m["hint"] = QString::fromStdString(p.hint);
    if (!p.guide.empty()) m["guide"] = QString::fromStdString(p.guide);
    if (!p.component.empty()) m["component"] = QString::fromStdString(p.component);
    return m;
}

QVariantMap toVariant(const eval::DofReport& d, const std::string& component) {
    QVariantMap m;
    m["design_dof"] = d.designDof;
    m["joint_dof"] = d.jointDof;
    QVariantList groups;
    for (auto& g : d.groups) groups.push_back(QString::fromStdString(g.text));
    if (!groups.isEmpty()) m["free"] = groups;
    if (d.unreliable) m["unreliable"] = QString::fromStdString(d.unreliableReason);
    m["text"] = QString::fromStdString(d.text(component));
    return m;
}

QVariantList toVariant(const std::vector<std::string>& v) {
    QVariantList l;
    for (auto& s : v) l.push_back(QString::fromStdString(s));
    return l;
}

std::string summarizeArgs(const Args& a) {
    std::string s;
    for (size_t i = 0; i < a.size(); ++i) {
        if (i) s += ", ";
        QJsonValue j = QJsonValue::fromVariant(a[i].toVariant());
        std::string t;
        if (j.isString()) t = "\"" + j.toString().toStdString() + "\"";
        else if (j.isObject() || j.isArray()) {
            QJsonDocument d = j.isObject() ? QJsonDocument(j.toObject()) : QJsonDocument(j.toArray());
            t = d.toJson(QJsonDocument::Compact).toStdString();
        } else t = a[i].toString().toStdString();
        s += t;
    }
    if (s.size() > 300) s = s.substr(0, 297) + "...";
    return s;
}

} // namespace rc::api
