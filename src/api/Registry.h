// One registration per script function [API-1]. From it come the script
// binding, list_api / describe_api, the query/edit split and the reference
// part of the guides [API-2]. api_lint fails the build when a function lacks
// a description or an example [API-3].
#pragma once

#include <QJSValue>
#include <functional>
#include <string>
#include <vector>

namespace rc::script {
struct CallContext;
}

namespace rc::api {

struct Arg {
    std::string name;
    std::string type;          // TypeScript-style type text, e.g. "string", "number | string", "{ doc?: string }"
    std::string doc;           // meaning, units
    bool optional = false;
};

using Impl = std::function<QJSValue(script::CallContext&, const std::vector<QJSValue>&)>;

struct FunctionDef {
    std::string name;
    std::string category;      // "project", "components", "sketches", "constraints", "anchors", "views", "maths", ...
    bool readOnly = true;      // R: query and edit; E: edit only [SCR-11]
    std::vector<Arg> args;
    std::string returns;       // TypeScript-style type of the reply
    std::string summary;       // one line for list_api
    std::string description;   // what it does
    std::string reply;         // the reply, field by field, with units [INSTR-13]
    std::vector<std::string> errors;
    std::vector<std::string> guides;
    std::string setup;         // optional edit script run before the example
    std::string example;       // a script that runs; tested on every build [TEST-4]
    Impl impl;
};

class Registry {
public:
    static const Registry& instance();

    const FunctionDef* find(const std::string& name) const;
    const std::vector<FunctionDef>& all() const { return functions_; }
    std::vector<std::string> categories() const;

    std::string signature(const FunctionDef& f) const;
    std::string describe(const FunctionDef& f) const;          // describe_api text [API-4]
    std::string list(const std::string& filter) const;          // list_api text
    std::vector<std::string> lint() const;                       // empty when complete

    void add(FunctionDef f);

private:
    Registry();
    std::vector<FunctionDef> functions_;
};

// Registration entry points, one per area.
void registerProjectFunctions(Registry& r);
void registerComponentFunctions(Registry& r);
void registerSketchFunctions(Registry& r);
void registerConstraintFunctions(Registry& r);
void registerQueryFunctions(Registry& r);
void registerMathFunctions(Registry& r);
void registerInstanceFunctions(Registry& r);
void registerLabelFunctions(Registry& r);
void registerMotionFunctions(Registry& r);
void registerBomFunctions(Registry& r);
void registerCableFunctions(Registry& r);

} // namespace rc::api
