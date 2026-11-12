// Grammar of the RobotCAD expression language [EXPR-*].
// Bison 3.8, C++ skeleton (lalr1.cc), typed values, locations.
%require "3.8"
%language "c++"
%define api.namespace {rc::expr::gen}
%define api.parser.class {Parser}
%define api.value.type variant
%define api.token.constructor
%define api.location.file none
%define parse.error detailed
%define parse.assert
%locations
%param { rc::expr::Driver& drv } { void* yyscanner }

%code requires {
#include "expr/Ast.h"
#include <string>
#include <vector>
namespace rc::expr { class Driver; }
struct RcNumberToken { double value = 0; std::string unit; };
}

%code {
#include "expr/Driver.h"
rc::expr::gen::Parser::symbol_type rcexpr_lex(rc::expr::Driver& drv, void* yyscanner);
#define yylex rcexpr_lex
using rc::expr::Node;
using rc::expr::NodePtr;
using rc::expr::BinOp;
using rc::expr::UnOp;
static int col(const rc::expr::gen::location& l) { return l.begin.column; }
}

%token END 0 "end of expression"
%token <RcNumberToken> NUMBER "number"
%token <std::string> IDENT "name"
%token PLUS "+" MINUS "-" STAR "*" SLASH "/" CARET "^"
%token LPAREN "(" RPAREN ")" COMMA "," DOT "."
%token QUESTION "?" COLON ":"
%token ASSIGN "=" DEFINE ":="
%token EQ "==" NE "!=" LT "<" LE "<=" GT ">" GE ">="
%token AND "and" OR "or" NOT "not" TRUE "true" FALSE "false"

%type <NodePtr> expr primary
%type <std::string> path
%type <std::vector<NodePtr>> args arglist

%right "?" ":"
%left "or"
%left "and"
%precedence "not"
%nonassoc "==" "!=" "<" "<=" ">" ">="
%left "+" "-"
%left "*" "/"
%precedence UMINUS
%right "^"

%start statement

%%

statement
  : expr END             { rc::expr::Statement s; s.kind = rc::expr::Statement::Kind::Expression; s.lhs = $1; drv.result = s; }
  | expr "=" expr END    { rc::expr::Statement s; s.kind = rc::expr::Statement::Kind::Equation; s.lhs = $1; s.rhs = $3; drv.result = s; }
  | IDENT ":=" expr END  { rc::expr::Statement s; s.kind = rc::expr::Statement::Kind::Definition; s.defined = $1; s.rhs = $3; drv.result = s; }
  ;

expr
  : expr "?" expr ":" expr       { $$ = Node::makeCond($1, $3, $5, col(@2)); }
  | expr "or" expr               { $$ = Node::makeBinary(BinOp::Or, $1, $3, col(@2)); }
  | expr "and" expr              { $$ = Node::makeBinary(BinOp::And, $1, $3, col(@2)); }
  | "not" expr                   { $$ = Node::makeUnary(UnOp::Not, $2, col(@1)); }
  | expr "==" expr               { $$ = Node::makeBinary(BinOp::Eq, $1, $3, col(@2)); }
  | expr "!=" expr               { $$ = Node::makeBinary(BinOp::Ne, $1, $3, col(@2)); }
  | expr "<" expr                { $$ = Node::makeBinary(BinOp::Lt, $1, $3, col(@2)); }
  | expr "<=" expr               { $$ = Node::makeBinary(BinOp::Le, $1, $3, col(@2)); }
  | expr ">" expr                { $$ = Node::makeBinary(BinOp::Gt, $1, $3, col(@2)); }
  | expr ">=" expr               { $$ = Node::makeBinary(BinOp::Ge, $1, $3, col(@2)); }
  | expr "+" expr                { $$ = Node::makeBinary(BinOp::Add, $1, $3, col(@2)); }
  | expr "-" expr                { $$ = Node::makeBinary(BinOp::Sub, $1, $3, col(@2)); }
  | expr "*" expr                { $$ = Node::makeBinary(BinOp::Mul, $1, $3, col(@2)); }
  | expr "/" expr                { $$ = Node::makeBinary(BinOp::Div, $1, $3, col(@2)); }
  | "-" expr %prec UMINUS        { $$ = Node::makeUnary(UnOp::Neg, $2, col(@1)); }
  | "+" expr %prec UMINUS        { $$ = $2; }
  | expr "^" expr                { $$ = Node::makeBinary(BinOp::Pow, $1, $3, col(@2)); }
  | primary                      { $$ = $1; }
  ;

primary
  : NUMBER                       { $$ = Node::makeNumber($1.value, $1.unit, col(@1)); }
  | "true"                       { $$ = Node::makeBool(true, col(@1)); }
  | "false"                      { $$ = Node::makeBool(false, col(@1)); }
  | path                         { $$ = Node::makeName($1, col(@1)); }
  | IDENT "(" args ")"           { $$ = Node::makeCall($1, $3, col(@1)); }
  | "(" expr ")"                 { $$ = $2; }
  ;

path
  : IDENT                        { $$ = $1; }
  | path "." IDENT               { $$ = $1 + "." + $3; }
  ;

args
  : %empty                       { }
  | arglist                      { $$ = $1; }
  ;

arglist
  : expr                         { $$.push_back($1); }
  | arglist "," expr             { $$ = $1; $$.push_back($3); }
  ;

%%

void rc::expr::gen::Parser::error(const location_type& l, const std::string& m) {
    drv.error = rc::expr::ParseError{m, l.begin.column};
}
