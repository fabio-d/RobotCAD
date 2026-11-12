// [API-3] The build fails if any registered function lacks a description or an example.
#include "api/Registry.h"

#include <QCoreApplication>
#include <cstdio>

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    auto gaps = rc::api::Registry::instance().lint();
    for (auto& g : gaps) std::fprintf(stderr, "api_lint: %s\n", g.c_str());
    if (!gaps.empty()) {
        std::fprintf(stderr, "api_lint: %zu documentation gap(s); every function needs a summary, description, "
                             "reply, example and documented arguments\n", gaps.size());
        return 1;
    }
    std::printf("api_lint: %zu functions documented\n", rc::api::Registry::instance().all().size());
    return 0;
}
