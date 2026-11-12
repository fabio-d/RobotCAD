/* Scanner of the RobotCAD expression language. Reentrant, for bison's C++ parser. */
%option reentrant noyywrap nounput noinput batch never-interactive nodefault
%option prefix="rcexpr_"
%option extra-type="rc::expr::Driver*"

%{
#include "expr/Driver.h"
#include <charconv>
#include <string>
#define YY_DECL rc::expr::gen::Parser::symbol_type rcexpr_lex(rc::expr::Driver& drv, void* yyscanner)
#define YY_USER_ACTION drv.loc.columns(yyleng);
using P = rc::expr::gen::Parser;
%}

DIGITS   [0-9]+
EXP      [eE][-+]?[0-9]+
NUM      ({DIGITS}(\.[0-9]*)?{EXP}?)|(\.[0-9]+{EXP}?)
ID       [A-Za-z_][A-Za-z0-9_]*

%%

%{
    drv.loc.step();
%}

[ \t\r\n]+      { drv.loc.step(); }

{NUM}{ID}?      {
                    // The longest decimal prefix is the number; the rest is its unit.
                    RcNumberToken t;
                    auto res = std::from_chars(yytext, yytext + yyleng, t.value, std::chars_format::general);
                    t.unit = std::string(res.ptr, (const char*)(yytext + yyleng));
                    return P::make_NUMBER(t, drv.loc);
                }

"and"           { return P::make_AND(drv.loc); }
"or"            { return P::make_OR(drv.loc); }
"not"           { return P::make_NOT(drv.loc); }
"true"          { return P::make_TRUE(drv.loc); }
"false"         { return P::make_FALSE(drv.loc); }
{ID}            { return P::make_IDENT(std::string(yytext, yyleng), drv.loc); }

":="            { return P::make_DEFINE(drv.loc); }
"=="            { return P::make_EQ(drv.loc); }
"!="            { return P::make_NE(drv.loc); }
"<="            { return P::make_LE(drv.loc); }
">="            { return P::make_GE(drv.loc); }
"&&"            { return P::make_AND(drv.loc); }
"||"            { return P::make_OR(drv.loc); }
"!"             { return P::make_NOT(drv.loc); }
"<"             { return P::make_LT(drv.loc); }
">"             { return P::make_GT(drv.loc); }
"="             { return P::make_ASSIGN(drv.loc); }
"+"             { return P::make_PLUS(drv.loc); }
"-"             { return P::make_MINUS(drv.loc); }
"*"             { return P::make_STAR(drv.loc); }
"/"             { return P::make_SLASH(drv.loc); }
"^"             { return P::make_CARET(drv.loc); }
"("             { return P::make_LPAREN(drv.loc); }
")"             { return P::make_RPAREN(drv.loc); }
","             { return P::make_COMMA(drv.loc); }
"."             { return P::make_DOT(drv.loc); }
"?"             { return P::make_QUESTION(drv.loc); }
":"             { return P::make_COLON(drv.loc); }

.               {
                    throw P::syntax_error(drv.loc, std::string("unexpected character `") + yytext + "`");
                }

<<EOF>>         { return P::make_END(drv.loc); }

%%

namespace rc::expr {

ParseResult parse(const std::string& text) {
    Driver drv;
    yyscan_t scanner;
    rcexpr_lex_init_extra(&drv, &scanner);
    YY_BUFFER_STATE buf = rcexpr__scan_bytes(text.data(), (int)text.size(), scanner);
    ParseResult r;
    try {
        gen::Parser parser(drv, scanner);
        int rc = parser.parse();
        if (rc == 0 && drv.result) r.statement = drv.result;
        else r.error = drv.error ? *drv.error : ParseError{"syntax error", drv.loc.begin.column};
    } catch (const gen::Parser::syntax_error& e) {
        r.error = ParseError{e.what(), e.location.begin.column};
    }
    rcexpr__delete_buffer(buf, scanner);
    rcexpr_lex_destroy(scanner);
    return r;
}

} // namespace rc::expr
