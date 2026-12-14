"""Read a local copy of the native assembly and measure R6/R7 interference."""
import json
import pathlib
import shutil
import sys

import pythoncom
import win32com.client


def value(obj, name, *args):
    member = getattr(obj, name)
    if callable(member) and not hasattr(member, "_oleobj_"):
        return member(*args)
    return member


project = pathlib.Path(sys.argv[1])
source = project / "cad" / "Product_Corrected_Reference"
scratch = pathlib.Path(__file__).resolve().parent / "Native_CAD"
scratch.mkdir(exist_ok=True)
for path in source.iterdir():
    if path.suffix.lower() in {".sldasm", ".sldprt"}:
        shutil.copy2(path, scratch / path.name)

assembly = scratch / "Group14_Complete_Assembly_CORRECTED.SLDASM"
report = {
    "assembly": assembly.name,
    "read_only": True,
    "requested_pair": ["R6_Worm_CORRECTED", "R7_Worm_Gear_CORRECTED"],
    "status": "IN_PROGRESS",
}
report_path = project.parents[1] / "Local_Validation" / "Native_CAD_Interference.json"


def record():
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False), flush=True)


def int_ref():
    return win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


sw = None
document = None
try:
    print("Starting local SOLIDWORKS COM session", flush=True)
    sw = win32com.client.DispatchEx("SldWorks.Application")
    report["solidworks_revision"] = value(sw, "RevisionNumber")
    print("SOLIDWORKS revision", report["solidworks_revision"], flush=True)
    errors = int_ref()
    warnings = int_ref()
    open_silent_read_only_resolved = 1 | 2 | 64
    document = sw.OpenDoc6(str(assembly), 2, open_silent_read_only_resolved, "", errors, warnings)
    report.update(open_errors=errors.value, open_warnings=warnings.value)
    print("Assembly open codes", errors.value, warnings.value, flush=True)
    if not document:
        raise RuntimeError("SOLIDWORKS did not load the native assembly")
    if not value(document, "IsOpenedReadOnly"):
        raise RuntimeError("Assembly did not open read-only")

    components = []
    for component in document.GetComponents(False):
        model = value(component, "GetModelDoc2")
        path = pathlib.Path(value(component, "GetPathName"))
        components.append({
            "name": component.Name2,
            "file": path.name,
            "resolved_in_test_copy": model is not None and scratch in path.resolve().parents,
            "future_version": bool(value(model.Extension, "IsFutureVersion")) if model else None,
        })
    report["components"] = components
    if len(components) != 8 or not all(c["resolved_in_test_copy"] and not c["future_version"] for c in components):
        raise RuntimeError("The eight native CAD components did not resolve from the test copy")

    manager = document.InterferenceDetectionManager
    manager.TreatCoincidenceAsInterference = False
    manager.TreatSubAssembliesAsComponents = False
    all_interferences = manager.GetInterferences() or ()
    report["interference_count"] = len(all_interferences)
    report["r6_r7_interferences"] = []
    for interference in all_interferences:
        names = [c.Name2 for c in interference.Components]
        if all(any(target in name for name in names) for target in report["requested_pair"]):
            report["r6_r7_interferences"].append({
                "components": names,
                "volume_mm3": float(interference.Volume) * 1e9,
            })
    report["status"] = "COMPLETED"
except Exception as error:
    report["status"] = "BLOCKED"
    report["error"] = str(error)
finally:
    try:
        if document is not None:
            sw.CloseDoc(value(document, "GetTitle"))
    finally:
        record()

sys.exit(report["status"] != "COMPLETED")
