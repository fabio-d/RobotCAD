// Expression language: parsing, canonical printing, units, phases, evaluation, AD.
#include "expr/Ast.h"
#include "expr/Semantics.h"
#include "solver/AutoDiff.h"

#include <QtTest>
#include <map>
#include <numbers>

using namespace rc::expr;

namespace {
class Table : public SymbolTable {
public:
    std::map<std::string, Symbol> syms;
    std::optional<Symbol> lookup(const std::string& p) const override {
        auto it = syms.find(p);
        if (it == syms.end()) return std::nullopt;
        return it->second;
    }
    std::vector<std::string> visibleNames() const override {
        std::vector<std::string> v;
        for (auto& [k, s] : syms) v.push_back(k);
        return v;
    }
};

Table standardTable() {
    Table t;
    t.syms["a"] = {ValueKind::Scalar, kLength, true};
    t.syms["b"] = {ValueKind::Scalar, kLength, true};
    t.syms["ang"] = {ValueKind::Scalar, kAngle, true};
    t.syms["count"] = {ValueKind::Scalar, kNone, false};
    t.syms["pitch"] = {ValueKind::Scalar, kLength, false};
    t.syms["outline.radius"] = {ValueKind::Scalar, kLength, true};
    t.syms["p"] = {ValueKind::Point, kLength, true};
    t.syms["q"] = {ValueKind::Point, kLength, true};
    t.syms["l1"] = {ValueKind::Line, kLength, true};
    return t;
}
} // namespace

class TestExpr : public QObject {
    Q_OBJECT
private slots:
    void parsesStatements() {
        auto r = parse("a + b = 100mm");
        QVERIFY(r.ok());
        QCOMPARE(int(r.statement->kind), int(Statement::Kind::Equation));
        QCOMPARE(QString::fromStdString(toText(*r.statement)), QString("a + b = 100mm"));

        r = parse("c := f(a, b)");
        QVERIFY(r.ok());
        QCOMPARE(int(r.statement->kind), int(Statement::Kind::Definition));

        r = parse("hole_radius < wall - 2mm");
        QVERIFY(r.ok());
        QCOMPARE(int(r.statement->kind), int(Statement::Kind::Expression));
    }

    void canonicalPrinting() {
        // Same expression in different spellings prints identically [XML-2].
        auto a = parse("(a+b)*2"), b = parse("( a + b ) * 2");
        QCOMPARE(toText(*a.statement), toText(*b.statement));
        QCOMPARE(QString::fromStdString(toText(*a.statement)), QString("(a + b) * 2"));
        QCOMPARE(QString::fromStdString(toText(*parse("a - (b - 1mm)").statement)), QString("a - (b - 1mm)"));
        QCOMPARE(QString::fromStdString(toText(*parse("a - b - 1mm").statement)), QString("a - b - 1mm"));
        QCOMPARE(QString::fromStdString(toText(*parse("-x^2").statement)), QString("-x^2"));
        QCOMPARE(QString::fromStdString(toText(*parse("(-x)^2").statement)), QString("(-x)^2"));
        QCOMPARE(QString::fromStdString(toText(*parse("2^3^2").statement)), QString("2^3^2"));
        QCOMPARE(QString::fromStdString(toText(*parse("(2^3)^2").statement)), QString("(2^3)^2"));
        QCOMPARE(QString::fromStdString(toText(*parse("0.1mm + 1e3mm").statement)), QString("0.1mm + 1000mm"));
        QCOMPARE(QString::fromStdString(toText(*parse("x > 1 ? 2 : 3").statement)), QString("x > 1 ? 2 : 3"));
        QCOMPARE(QString::fromStdString(toText(*parse("not a and b").statement)), QString("not a and b"));
        // Round trip of an awkward double.
        double v = 0.1 + 0.2;
        auto txt = formatNumber(v) + "mm";
        QCOMPARE(parse(txt).statement->lhs->number, v);
    }

    void syntaxErrorsHaveColumns() {
        auto r = parse("a + * b");
        QVERIFY(!r.ok());
        QCOMPARE(r.error->column, 5);
        r = parse("a $ b");
        QVERIFY(!r.ok());
        QVERIFY(QString::fromStdString(r.error->message).contains("unexpected character"));
        QCOMPARE(r.error->column, 3);
    }

    void numbersAndUnits() {
        auto r = parse("3mm");
        QCOMPARE(r.statement->lhs->number, 3.0);
        QCOMPARE(QString::fromStdString(r.statement->lhs->unit), QString("mm"));
        r = parse("2.5e2deg");
        QCOMPARE(r.statement->lhs->number, 250.0);
        QCOMPARE(QString::fromStdString(r.statement->lhs->unit), QString("deg"));
        QVERIFY(parseUnitSpec("mm/rad"));
        QCOMPARE(parseUnitSpec("mm^2")->dim, (Dim{2, 0}));
        QVERIFY(!parseUnitSpec("furlong"));
    }

    void unitChecking() {
        auto t = standardTable();
        // [EXPR-6] mm + deg is a rejection.
        auto r = typeCheck(*parse("a + ang").statement, t, Phase::Solve);
        QVERIFY(!r.ok());
        QVERIFY(QString::fromStdString(r.error).contains("unit mismatch"));
        r = typeCheck(*parse("a + b = 100mm").statement, t, Phase::Solve);
        QVERIFY(r.ok());
        r = typeCheck(*parse("a = 100deg").statement, t, Phase::Solve);
        QVERIFY(!r.ok());
        r = typeCheck(*parse("a * b = 100mm^2").statement, t, Phase::Solve);
        QVERIFY2(r.ok(), r.error.c_str());
        r = typeCheck(*parse("sqrt(a * b) = 10mm").statement, t, Phase::Solve);
        QVERIFY(r.ok());
        r = typeCheck(*parse("sin(a) = 0").statement, t, Phase::Solve);
        QVERIFY(!r.ok());
        r = typeCheck(*parse("3furlong").statement, t, Phase::Solve);
        QVERIFY(QString::fromStdString(r.error).contains("unknown unit"));
        // A bare 0 is zero in any unit; any other bare number is not.
        r = typeCheck(*parse("a = 0").statement, t, Phase::Solve);
        QVERIFY2(r.ok(), r.error.c_str());
        r = typeCheck(*parse("a - b = -0").statement, t, Phase::Solve);
        QVERIFY2(r.ok(), r.error.c_str());
        r = typeCheck(*parse("a + 0 = 5mm").statement, t, Phase::Solve);
        QVERIFY2(r.ok(), r.error.c_str());
        r = typeCheck(*parse("a = 1").statement, t, Phase::Solve);
        QVERIFY(!r.ok());
    }

    void phases() {
        auto t = standardTable();
        // [EXPR-4] floor over dimensions rejected; over parameters fine.
        QVERIFY(!typeCheck(*parse("floor(a / 2mm) = 3").statement, t, Phase::Solve).ok());
        QVERIFY(typeCheck(*parse("floor(pitch / 2mm)").statement, t, Phase::Parameter).ok());
        QVERIFY(!typeCheck(*parse("a > b ? a : b").statement, t, Phase::Solve).ok());
        QVERIFY(typeCheck(*parse("a > b ? a : b").statement, t, Phase::Check).ok());
        // [EVAL-2] parameter depending on a dimension.
        auto r = typeCheck(*parse("pitch * 2 + a").statement, t, Phase::Parameter);
        QVERIFY(!r.ok());
        QVERIFY(QString::fromStdString(r.error).contains("EVAL-2"));
        // [EXPR-3] min/max/abs accepted with a warning.
        r = typeCheck(*parse("max(a, b) = 4mm").statement, t, Phase::Solve);
        QVERIFY(r.ok());
        QCOMPARE(int(r.warnings.size()), 1);
    }

    void didYouMean() {
        auto t = standardTable();
        auto r = typeCheck(*parse("outline.radus = 3mm").statement, t, Phase::Solve);
        QVERIFY(!r.ok());
        QVERIFY2(QString::fromStdString(r.error).contains("did you mean `outline.radius`"), r.error.c_str());
    }

    void evaluateDouble() {
        EvalContext<double> ctx;
        ctx.constant = [](double v) { return v; };
        ctx.toDouble = [](double v) { return v; };
        ctx.lookup = [](const std::string& n) -> std::optional<Value<double>> {
            Value<double> v;
            if (n == "a") { v.v[0] = 3; return v; }
            if (n == "p") { v.kind = ValueKind::Point; v.v[0] = 0; v.v[1] = 0; return v; }
            if (n == "q") { v.kind = ValueKind::Point; v.v[0] = 3; v.v[1] = 4; return v; }
            return std::nullopt;
        };
        QCOMPARE(evaluate(parse("a * 2 + 1mm").statement->lhs, ctx).v[0], 7.0);
        QCOMPARE(evaluate(parse("distance(p, q)").statement->lhs, ctx).v[0], 5.0);
        QCOMPARE(evaluate(parse("90deg").statement->lhs, ctx).v[0], std::numbers::pi / 2);
        QCOMPARE(evaluate(parse("mod(7, 3)").statement->lhs, ctx).v[0], 1.0);
        QCOMPARE(evaluate(parse("a > 2 ? 1 : 0").statement->lhs, ctx).v[0], 1.0);
        QCOMPARE(evaluate(parse("2^10").statement->lhs, ctx).v[0], 1024.0);
        // [CHK-1] Comparisons allow the solver's tiny error: a solved 45 degrees is 45deg.
        ctx.lookup = [](const std::string& n) -> std::optional<Value<double>> {
            Value<double> v;
            if (n == "ang") { v.v[0] = std::numbers::pi / 4 + 3e-11; return v; }
            if (n == "a") { v.v[0] = 3; return v; }
            return std::nullopt;
        };
        QVERIFY(evaluate(parse("ang == 45deg").statement->lhs, ctx).b);
        QVERIFY(!evaluate(parse("ang != 45deg").statement->lhs, ctx).b);
        QVERIFY(evaluate(parse("ang <= 45deg").statement->lhs, ctx).b);
        QVERIFY(!evaluate(parse("ang == 45.01deg").statement->lhs, ctx).b);
        QVERIFY(!evaluate(parse("a == 3.001mm").statement->lhs, ctx).b);
    }

    void autodiffGradients() {
        rc::ad::Graph g;
        rc::ad::Var x{&g, g.variable(0)}, y{&g, g.variable(1)};
        auto f = x * x * y + rc::ad::sin(y) - rc::ad::atan2(y, x) + rc::ad::sqrt(x * x + y * y);
        std::vector<double> X = {1.3, 0.7}, vals, scratch, row(2, 0.0);
        g.evaluate(X, vals);
        g.gradient(f.id, vals, scratch, row);
        // Compare with central differences.
        auto F = [&](double a, double b) { return a * a * b + std::sin(b) - std::atan2(b, a) + std::sqrt(a * a + b * b); };
        double h = 1e-6;
        QVERIFY(std::abs(row[0] - (F(1.3 + h, 0.7) - F(1.3 - h, 0.7)) / (2 * h)) < 1e-7);
        QVERIFY(std::abs(row[1] - (F(1.3, 0.7 + h) - F(1.3, 0.7 - h)) / (2 * h)) < 1e-7);
        QCOMPARE(vals[size_t(f.id)], F(1.3, 0.7));
    }
};

QTEST_GUILESS_MAIN(TestExpr)
#include "test_expr.moc"
