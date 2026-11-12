// Internal glue between the flex scanner and the bison parser.
#pragma once

#include "expr/Ast.h"
#include "expr/Parser.hpp"

namespace rc::expr {

class Driver {
public:
    gen::location loc;
    std::optional<Statement> result;
    std::optional<ParseError> error;
};

} // namespace rc::expr
