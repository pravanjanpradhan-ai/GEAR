// fusion_spur_gear_fixed.cpp
#include <Core/CoreAll.h>
#include <Fusion/FusionAll.h>
#include <Cam/CamAll.h>

#include <cmath>
#include <string>

using namespace adsk::core;
using namespace adsk::fusion;
using namespace adsk::cam;

Ptr<Application> app;
Ptr<UserInterface> ui;

// Helper to show errors
static void showMessage(const std::string& msg)
{
    if (ui)
        ui->messageBox(msg.c_str());
}

extern "C" XI_EXPORT bool run(const char* context)
{
    try
    {
        app = Application::get();
        if (!app)
            return false;

        ui = app->userInterface();
        if (!ui)
            return false;

        // Parameters (tweak if you like)
        int numTeeth = 24;            // number of teeth
        double module = 2.0;          // approximate module (mm)
        double thickness = 6.0;       // gear thickness mm
        double toothHeight = 3.0;     // radial tooth height mm
        double boreDiameter = 6.0;    // center hole mm

        // derived
        double pitchDiameter = module * numTeeth;
        double pitchRadius = pitchDiameter / 2.0;
        double baseRadius = pitchRadius - (toothHeight * 0.4);
        double outerRadius = pitchRadius + toothHeight;

        // === Get Design ===
        Ptr<Product> activeProduct = app->activeProduct();
        if (!activeProduct)
        {
            showMessage("No active product. Aborting.");
            return false;
        }
        Ptr<Design> design = activeProduct ? activeProduct->cast<Design>() : nullptr;
        if (!design)
        {
            showMessage("No active Fusion design. Aborting.");
            return false;
        }

        Ptr<Component> rootComp = design->rootComponent();
        if (!rootComp)
        {
            showMessage("Failed to get root component.");
            return false;
        }

        // Create a new occurrence/component for the gear
        Ptr<Occurrences> allOccs = rootComp->occurrences();
        Ptr<Matrix3D> transform = Matrix3D::create();
        Ptr<Occurrence> newOcc = allOccs->addNewComponent(transform);
        Ptr<Component> comp = newOcc->component();
        if (!comp)
        {
            showMessage("Failed to create new component.");
            return false;
        }

        // Sketch the pitch circle on the XY plane
        Ptr<Sketches> sketches = comp->sketches();
        Ptr<ConstructionPlane> xyPlane = comp->xYConstructionPlane();
        Ptr<Sketch> baseSketch = sketches->add(xyPlane);
        Ptr<SketchCurves> sketchCurves = baseSketch->sketchCurves();
        Ptr<SketchCircles> sketchCircles = sketchCurves->sketchCircles();
        sketchCircles->addByCenterRadius(Point3D::create(0, 0, 0), pitchRadius);

        // Get profile and extrude base disk
        Ptr<Profiles> profiles = baseSketch->profiles();
        if (!profiles || profiles->count() == 0)
        {
            showMessage("No profile for base circle. Aborting.");
            return false;
        }
        Ptr<Profile> baseProfile = profiles->item(0);

        Ptr<ExtrudeFeatures> extrudes = comp->features()->extrudeFeatures();
        Ptr<ValueInput> thicknessInput = ValueInput::createByReal(thickness);
        Ptr<ExtrudeFeatureInput> extInput = extrudes->createInput(baseProfile, FeatureOperations::NewBodyFeatureOperation);
        extInput->setDistanceExtent(false, thicknessInput);
        Ptr<ExtrudeFeature> baseExtrude = extrudes->add(extInput);
        if (!baseExtrude)
        {
            showMessage("Failed to extrude base disk.");
            return false;
        }

        // Create a tooth sketch on the same XY plane, positioned at angle 0
        Ptr<Sketch> toothSketch = sketches->add(xyPlane);
        Ptr<SketchCurves> toothCurves = toothSketch->sketchCurves();
        Ptr<SketchLines> skLines = toothCurves->sketchLines();

        // Compute tooth geometry (approx rectangular/trapezoid tooth)
        const double PI = 3.14159265358979323846;
        double pitchCircumference = 2.0 * PI * pitchRadius;
        double circularPitch = pitchCircumference / numTeeth;
        double toothWidthAtPitch = circularPitch * 0.55; // 55% of pitch occupied by tooth
        double halfAng = (toothWidthAtPitch / pitchRadius) / 2.0; // radians

        double innerR = baseRadius;
        double outerR = outerRadius;

        // points at -halfAng and +halfAng
        double x1 = innerR * std::cos(-halfAng);
        double y1 = innerR * std::sin(-halfAng);
        double x2 = outerR * std::cos(-halfAng);
        double y2 = outerR * std::sin(-halfAng);
        double x3 = outerR * std::cos(halfAng);
        double y3 = outerR * std::sin(halfAng);
        double x4 = innerR * std::cos(halfAng);
        double y4 = innerR * std::sin(halfAng);

        Ptr<SketchLine> l1 = skLines->addByTwoPoints(Point3D::create(x1, y1, 0), Point3D::create(x2, y2, 0));
        Ptr<SketchLine> l2 = skLines->addByTwoPoints(Point3D::create(x2, y2, 0), Point3D::create(x3, y3, 0));
        Ptr<SketchLine> l3 = skLines->addByTwoPoints(Point3D::create(x3, y3, 0), Point3D::create(x4, y4, 0));
        Ptr<SketchLine> l4 = skLines->addByTwoPoints(Point3D::create(x4, y4, 0), Point3D::create(x1, y1, 0));

        Ptr<Profiles> toothProfiles = toothSketch->profiles();
        if (!toothProfiles || toothProfiles->count() == 0)
        {
            showMessage("No tooth profile created. Aborting.");
            return false;
        }
        Ptr<Profile> toothProfile = toothProfiles->item(0);

        // Extrude tooth and join to base
        Ptr<ExtrudeFeatureInput> toothExtInput = extrudes->createInput(toothProfile, FeatureOperations::JoinFeatureOperation);
        Ptr<ValueInput> toothDist = ValueInput::createByReal(thickness);
        toothExtInput->setDistanceExtent(false, toothDist);
      
        toothExtInput->isSolid(true);
        Ptr<ExtrudeFeature> toothExtrude = extrudes->add(toothExtInput);
        if (!toothExtrude)
        {
            showMessage("Failed to extrude tooth.");
            return false;
        }

        // Create circular pattern of the extrude feature
        Ptr<CircularPatternFeatures> patternFeats = comp->features()->circularPatternFeatures();
        Ptr<ObjectCollection> entities = ObjectCollection::create();
        // NOTE: the API sometimes expects Faces/Bodies/Features depending on overload; patterning the feature is OK here
        entities->add(toothExtrude);

        Ptr<ConstructionAxis> axis = comp->zConstructionAxis();
        Ptr<ValueInput> quantity = ValueInput::createByReal(static_cast<double>(numTeeth));

        // Pseudocode plan:
        // 1. The error is caused by calling patternFeats->createInput(entities, axis, quantity) with 3 arguments.
        // 2. According to the Fusion API, CircularPatternFeatures::createInput only takes 2 arguments: entities and axis.
        // 3. The quantity should be set on the CircularPatternFeatureInput object after creation, not passed to createInput.
        // 4. Fix: Call createInput with 2 arguments, then call pattInput->quantity(quantity).

        Ptr<CircularPatternFeatureInput> pattInput = patternFeats->createInput(entities, axis);
        pattInput->quantity(quantity);
        Ptr<CircularPatternFeature> patt = patternFeats->add(pattInput);
        if (!patt)
        {
            showMessage("Failed to create circular pattern.");
            return false;
        }

        // Create center bore (cut)
        Ptr<Sketch> boreSketch = sketches->add(xyPlane);
        Ptr<SketchCurves> boreCurves = boreSketch->sketchCurves();
        Ptr<SketchCircles> boreCircles2 = boreCurves->sketchCircles();
        boreCircles2->addByCenterRadius(Point3D::create(0, 0, 0), boreDiameter / 2.0);

        Ptr<Profile> boreProfile = boreSketch->profiles()->item(0);
        Ptr<ExtrudeFeatureInput> boreExtInput = extrudes->createInput(boreProfile, FeatureOperations::CutFeatureOperation);
        Ptr<ValueInput> boreDist = ValueInput::createByReal(thickness + 1.0);
        boreExtInput->setDistanceExtent(false, boreDist);
        extrudes->add(boreExtInput);

        showMessage("C++ spur gear created: " + std::to_string(numTeeth) + " teeth.");
    }
    catch (std::exception& e)
    {
        if (app && app->userInterface())
            app->userInterface()->messageBox(e.what());
        return false;
    }
    catch (...)
    {
        if (ui)
            ui->messageBox("Unknown error in add-in run().");
        return false;
    }

    return true;
}

extern "C" XI_EXPORT bool stop(const char* context)
{
    if (ui)
    {
        ui->messageBox("Stop addin");
        ui = nullptr;
    }

    return true;
}
