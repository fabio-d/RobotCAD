#include "api/Registry.h"

#include <algorithm>
#include <set>
#include <sstream>

namespace rc::api {

const Registry& Registry::instance() {
    static const Registry r;
    return r;
}

Registry::Registry() {
    registerProjectFunctions(*this);
    registerComponentFunctions(*this);
    registerSketchFunctions(*this);
    registerConstraintFunctions(*this);
    registerQueryFunctions(*this);
    registerMathFunctions(*this);
    registerInstanceFunctions(*this);
    registerLabelFunctions(*this);
    registerMotionFunctions(*this);
    registerBomFunctions(*this);
    registerCableFunctions(*this);
    std::stable_sort(functions_.begin(), functions_.end(),
                     [](auto& a, auto& b) { return a.category != b.category ? a.category < b.category : a.name < b.name; });
}

void Registry::add(FunctionDef f) { functions_.push_back(std::move(f)); }

const FunctionDef* Registry::find(const std::string& name) const {
    for (auto& f : functions_)
        if (f.name == name) return &f;
    return nullptr;
}

std::vector<std::string> Registry::categories() const {
    std::vector<std::string> c;
    for (auto& f : functions_)
        if (std::find(c.begin(), c.end(), f.category) == c.end()) c.push_back(f.category);
    return c;
}

std::string Registry::signature(const FunctionDef& f) const {
    std::string s = f.name + "(";
    size_t width = s.size();
    for (size_t i = 0; i < f.args.size(); ++i) {
        std::string a = f.args[i].name + (f.args[i].optional ? "?" : "") + ": " + f.args[i].type;
        if (i) {
            s += ",";
            if (width + a.size() > 90) {
                s += "\n" + std::string(f.name.size() + 1, ' ');
                width = f.name.size() + 1;
            } else {
                s += " ";
                width += 2;
            }
        }
        s += a;
        width += a.size();
    }
    s += "): " + f.returns;
    return s;
}

std::string Registry::describe(const FunctionDef& f) const {
    std::ostringstream o;
    o << signature(f) << "\n\n";
    o << f.description << "\n";
    o << (f.readOnly ? "Read-only: available in `query` and `edit` scripts.\n"
                     : "Changes the design: kept in `edit` scripts; in a `query` script it changes only the query's own copy, "
                       "to try a what-if, and is discarded at the end.\n");
    if (!f.args.empty()) {
        o << "\nArguments:\n";
        for (auto& a : f.args) o << "  " << a.name << (a.optional ? " (optional)" : "") << ": " << a.doc << "\n";
    }
    o << "\nReply: " << f.reply << "\n";
    if (!f.errors.empty()) {
        o << "\nErrors:\n";
        for (auto& e : f.errors) o << "  - " << e << "\n";
    }
    if (!f.guides.empty()) {
        o << "\nSee:";
        for (auto& g : f.guides) o << " guide \"" << g << "\"";
        o << "\n";
    }
    o << "\nExample:\n";
    std::istringstream ex(f.example);
    std::string line;
    while (std::getline(ex, line)) o << "  " << line << "\n";
    return o.str();
}

std::string Registry::list(const std::string& filter) const {
    std::ostringstream o;
    std::string cat;
    int count = 0;
    for (auto& f : functions_) {
        if (!filter.empty() && f.name.find(filter) == std::string::npos && f.category != filter &&
            f.summary.find(filter) == std::string::npos)
            continue;
        if (f.category != cat) {
            cat = f.category;
            o << (count ? "\n" : "") << "[" << cat << "]\n";
        }
        o << "  " << f.name << (f.readOnly ? "  (R)" : "  (E)") << "  " << f.summary << "\n";
        ++count;
    }
    if (!count) o << "No function matches \"" << filter << "\". Categories: " << [&] {
        std::string s;
        for (auto& c : categories()) s += (s.empty() ? "" : ", ") + c;
        return s;
    }() << "\n";
    else o << "\n(R) query and edit, (E) edit only. describe_api(name) gives the full reference.\n";
    return o.str();
}

std::vector<std::string> Registry::lint() const {
    std::vector<std::string> gaps;
    std::set<std::string> seen;
    for (auto& f : functions_) {
        if (!seen.insert(f.name).second) gaps.push_back(f.name + ": registered twice");
        if (f.summary.empty()) gaps.push_back(f.name + ": no summary");
        if (f.description.empty()) gaps.push_back(f.name + ": no description");
        if (f.reply.empty()) gaps.push_back(f.name + ": no reply description");
        if (f.example.empty()) gaps.push_back(f.name + ": no example");
        if (f.category.empty()) gaps.push_back(f.name + ": no category");
        if (!f.impl) gaps.push_back(f.name + ": no implementation");
        for (auto& a : f.args)
            if (a.doc.empty() || a.type.empty()) gaps.push_back(f.name + ": argument " + a.name + " is not documented");
    }
    return gaps;
}

} // namespace rc::api
