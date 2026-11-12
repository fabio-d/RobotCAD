// Argument and reply conversion between JavaScript and the engine.
#pragma once

#include "core/Problem.h"
#include "eval/ComponentSystem.h"
#include "script/Context.h"

#include <QJSValue>
#include <QVariant>
#include <optional>
#include <string>
#include <vector>

namespace rc::api {

using Args = std::vector<QJSValue>;

std::string argString(script::CallContext& ctx, const Args& a, size_t i, const char* name);
std::optional<std::string> optArgString(script::CallContext& ctx, const Args& a, size_t i, const char* name);
double argNumber(script::CallContext& ctx, const Args& a, size_t i, const char* name);
QJSValue argObject(script::CallContext& ctx, const Args& a, size_t i, const char* name, bool optional = true);

std::optional<std::string> field(const QJSValue& obj, const char* key);
std::optional<double> numberField(const QJSValue& obj, const char* key);
bool boolField(const QJSValue& obj, const char* key, bool def = false);
std::vector<std::string> stringListField(script::CallContext& ctx, const QJSValue& obj, const char* key);

// A value given as a number (in `defaultUnit`) or as expression text ("3mm").
std::string valueText(script::CallContext& ctx, const QJSValue& v, const char* defaultUnit, const char* what);

// A value in a unit, as a number in internal units (mm, rad).
double numberIn(script::CallContext& ctx, const QJSValue& v, const std::string& unit, const char* what);

Rejection badArgument(script::CallContext& ctx, const std::string& message);

// True for JavaScript arrays and array-like sequences (e.g. converted lists).
bool isArrayLike(const QJSValue& v);

// A fresh JavaScript object with the own properties of `from` (or empty), so
// nested arrays stay real arrays.
QJSValue cloneObject(script::CallContext& ctx, const QJSValue& from);

QVariantMap toVariant(const Problem& p);
QVariantMap toVariant(const eval::DofReport& d, const std::string& component);
QVariantList toVariant(const std::vector<std::string>& v);

// A short JSON-ish summary of arguments for the trace.
std::string summarizeArgs(const Args& a);

} // namespace rc::api
