"""One-shot read-only R97 scene inspection, before the R91 sampling loop."""
import json
import pegasus_app


class MaterialObservedApp(pegasus_app.PegasusApp):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        evidence = {}
        try:
            import omni.usd
            from pxr import Sdf
            stage = omni.usd.get_context().get_stage()
            evidence["layers"] = sorted(layer.realPath or layer.identifier for layer in stage.GetUsedLayers())
            evidence["assets"] = sorted({
                (value.path, value.resolvedPath)
                for prim in stage.Traverse() for attr in prim.GetAttributes()
                if attr.GetTypeName() == Sdf.ValueTypeNames.Asset
                for value in (attr.Get(),) if value and value.path
            })
        except Exception as error:
            evidence["stage_diagnostic_error"] = repr(error)
        try:
            import omni.mdl.neuraylib
            library = omni.mdl.neuraylib.get_neuraylib()
            module = library.createMdlModule("OmniPBR.mdl")
            evidence["omnipbr_module_valid"] = bool(module and module.valid())
            if evidence["omnipbr_module_valid"]:
                library.destroyMdlModule(module)
        except Exception as error:
            evidence["mdl_diagnostic_error"] = repr(error)
        print("EXP001_ASSETS " + json.dumps(evidence), flush=True)


pegasus_app.PegasusApp = MaterialObservedApp
