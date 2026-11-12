// References between members of a Component: who refers to a member, and
// rewriting all references on rename [NAME-5, REF-1].
#pragma once

#include "core/Model.h"

#include <string>
#include <vector>

namespace rc::api {

// Kinds: parameter, dimension, entity (needs sketch), sketch, layer, anchor,
// feature, constraint, check.
std::vector<std::string> referrers(const Component& c, const std::string& kind, const std::string& name,
                                   const std::string& sketch = {});

void renameMember(Component& c, const std::string& kind, const std::string& from, const std::string& to,
                  const std::string& sketch = {});

// Renames keys of resolved values after a member rename.
void renameResolved(ResolvedValues& r, const std::string& kind, const std::string& from, const std::string& to,
                    const std::string& sketch = {});

} // namespace rc::api
