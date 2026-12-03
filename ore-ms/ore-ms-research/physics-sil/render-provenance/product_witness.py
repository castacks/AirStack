"""Read and verify product identity for the T13 native frame witnesses."""

from numbers import Integral


def product_key(product):
    return "rp_" + product.rsplit("/", 1)[-1]


def require_product(products, expected):
    if not isinstance(expected, str) or not expected.startswith("/") or products.count(expected) != 1:
        raise ValueError("expected USD render product is missing or duplicated")
    if sum(product_key(product) == product_key(expected) for product in products) != 1:
        raise ValueError("Replicator render product name is ambiguous in the composed stage")


def completion_record(payload, received_at_ns, parse_rendered_event):
    """Decode the vendor result while the NEW_FRAME callback still owns it."""
    record = {"ns": received_at_ns, "numerator": int(payload["swh_frame_number"]),
              "product_handle": int(payload["product_path_handle"]), "status": int(payload["render_status"]),
              "progression": int(payload["progression"]), "render_product": None}
    try:
        if record["product_handle"] <= 0 or int(payload["results"]) <= 0:
            raise ValueError("native completion event is missing its product handle or result")
        product = parse_rendered_event(payload["product_path_handle"], payload["results"])[0]
        if not isinstance(product, str) or not product.startswith("/"):
            raise ValueError("native completion event did not resolve to a USD product path")
        record["render_product"] = product
    except (KeyError, TypeError, ValueError, IndexError, RuntimeError) as error:
        record["decode_error"] = str(error)
    return record


def writer_receipt(writer):
    node = writer.get_node()
    packet = writer.packet
    ref = packet.get("reference_time")
    if (isinstance(ref, (list, tuple)) and len(ref) == 2
            and all(isinstance(part, Integral) and not isinstance(part, bool) for part in ref)):
        ref = [int(part) for part in ref]
    else:
        ref = None
    return {"node": str(node.get_prim_path()),
            "render_products": [str(path) for path in node.get_attribute("inputs:renderProducts").get()],
            "packet_product_keys": sorted(key for key in packet if key.startswith("rp_")),
            "reference": ref}


def bound_events(frame, survey):
    """Select completion candidates by decoded native product before frozen frame admission."""
    product = survey["render_product"]
    require_product(survey["render_products"], product)
    if frame["render_product"] != product or frame["dispatcher_products"].count(product) != 1:
        raise ValueError("dispatcher does not witness the expected render product")

    receipts = frame["writer_products"]
    nodes = [row["node"] for row in receipts]
    if len(set(nodes)) != 2 or len(receipts) != 2 or any(not node.startswith("/") for node in nodes):
        raise ValueError("missing separate depth and instance writer graph bindings")
    for row, ref in zip(receipts, (frame["depth_reference"], frame["instance_reference"]), strict=True):
        if row["render_products"] != [product] or row["packet_product_keys"] != [product_key(product)]:
            raise ValueError("writer attachment or packet metadata identifies the wrong render product")
        if row["reference"] != ref:
            raise ValueError("writer reference disagrees with its ReferenceTime annotation")

    events = [event for event in frame["new_frame_events"] if event["numerator"] == frame["depth_reference"][0]]
    if any(not event.get("render_product") or event.get("decode_error") for event in events):
        raise ValueError("unresolved completion event product for the candidate frame")
    return [event for event in events if event["render_product"] == product]
