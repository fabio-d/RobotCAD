// Views: sketch images and attaching images to the reply.
#include "api/Common.h"
#include "eval/ComponentSystem.h"
#include "render/SketchImage.h"

namespace rc::api {

void registerQueryFunctions(Registry& r) {
    r.add({.name = "render_sketch",
           .category = "views",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"sketch", "string", "sketch name", false},
                    {"options", "{ width?: number, height?: number, labels?: boolean, highlight?: string[] }",
                     "image size in pixels (default 640 x 480, at most 1600), entity labels (default on), entities "
                     "to draw in red", true}},
           .returns = "string",
           .summary = "Render a sketch to an image; returns a handle for attach()",
           .description = "Draws the solved sketch: entities with their names and direction arrows, Bezier control "
                          "polygons dotted, construction geometry dashed, sketch axes, a scale bar. The image is "
                          "returned to you only if you pass the handle to attach() [REP-6]. Images catch gross "
                          "errors; measure to establish correctness [PRI-5]. For 3D use render_view.",
           .reply = "an image handle such as \"image:1\".",
           .errors = {"unknown sketch", "size above the cap"},
           .guides = {"sketches"},
           .setup = "create_sketch(\"Main\", \"profile\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"profile\", circle(\"rim\", {radius: 20}));",
           .example = "attach(render_sketch(\"Main\", \"profile\"), \"The profile\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string sketch = argString(ctx, a, 1, "sketch");
               QJSValue opts = argObject(ctx, a, 2, "options");
               const Component& c = ctx.component(comp);
               if (!c.sketch(sketch)) throw reject("unknown_sketch", "render_sketch: " + q(comp) + " has no sketch " + q(sketch), {}, "sketches");
               render::SketchImageOptions o;
               o.width = int(numberField(opts, "width").value_or(640));
               o.height = int(numberField(opts, "height").value_or(480));
               if (o.width < 64 || o.height < 64 || o.width > script::kMaxImageSide || o.height > script::kMaxImageSide)
                   throw badArgument(ctx, "image size must be between 64 and " + std::to_string(script::kMaxImageSide) + " pixels per side [REP-7]");
               o.labels = boolField(opts, "labels", true);
               o.highlight = stringListField(ctx, opts, "highlight");
               o.title = comp + " / " + sketch;
               eval::ComponentSystem cs(ctx.project, c, ctx.project.resolvedFor(comp));
               auto geo = cs.sketchGeometry();
               script::Image img;
               img.handle = "image:" + std::to_string(ctx.nextImage++);
               img.png = render::renderSketch(geo[sketch], o);
               img.width = o.width;
               img.height = o.height;
               ctx.rendered.push_back(img);
               return QJSValue(QString::fromStdString(img.handle));
           }});

    r.add({.name = "attach",
           .category = "views",
           .readOnly = true,
           .args = {{"handle", "string | { handle: string }", "an image handle from a render function, or render_view's reply", false},
                    {"label", "string", "what the image shows; it is returned with the image", false}},
           .returns = "undefined",
           .summary = "Return a rendered image to the caller",
           .description = "Only attached images are returned [REP-6], so a render inside a loop is not returned by "
                          "accident. At most 8 images per call [REP-7]; more is an error.",
           .reply = "nothing; the image appears in the tool result with its label.",
           .errors = {"unknown handle", "too many images"},
           .guides = {"scripts"},
           .setup = "create_sketch(\"Main\", \"profile\", \"origin.xy\");",
           .example = "attach(render_sketch(\"Main\", \"profile\"), \"Empty profile\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               // A handle, or a reply object that carries one (render_view).
               std::string h = (!a.empty() && a[0].isObject() && a[0].property("handle").isString())
                                   ? a[0].property("handle").toString().toStdString()
                                   : argString(ctx, a, 0, "handle");
               std::string label = argString(ctx, a, 1, "label");
               for (auto& img : ctx.rendered)
                   if (img.handle == h) {
                       if (int(ctx.attached.size()) >= script::kMaxImagesPerCall)
                           throw badArgument(ctx, "at most " + std::to_string(script::kMaxImagesPerCall) +
                                                      " images can be attached per call [REP-7]");
                       auto copy = img;
                       copy.label = label + (img.caption.empty() ? "" : " [" + img.caption + "]");
                       ctx.attached.push_back(copy);
                       return QJSValue();
                   }
               throw badArgument(ctx, "unknown image handle " + q(h));
           }});
}

} // namespace rc::api
