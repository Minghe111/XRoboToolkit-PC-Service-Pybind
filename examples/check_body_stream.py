"""Compare successive body tracking snapshots. No pose data is printed."""
import time


def snapshot(sdk):
    # These caches use separate locks. Sample over a window, not one callback.
    state = sdk.get_stream_diagnostics()
    body, arrays = sdk.get_body_parse_counts()
    return dict(state, body_present=body, joint_arrays=arrays,
                stamps=tuple(sdk.get_body_joints_timestamp()))


def compare(before, after):
    fields = ("json_seq", "head_seq", "body_present", "joint_arrays",
              "parse_error_count", "disconnect_count")
    delta = {key: after[key] - before[key] for key in fields}
    if any(value < 0 for value in delta.values()) or delta["disconnect_count"]:
        return {"status": "new baseline needed"}
    if not after["server_online"] or not after["device_online"]:
        return {"status": "offline"}
    if len(before["stamps"]) != 24 or len(after["stamps"]) != 24:
        raise ValueError("expected 24 joint timestamps per snapshot")

    pairs = list(zip(before["stamps"], after["stamps"]))
    if not delta["json_seq"]:
        status = "no state callbacks"
    elif not delta["body_present"]:
        status = "no Body sections"
    elif not delta["joint_arrays"]:
        status = "no joints arrays"
    elif any(end < start for start, end in pairs):
        status = "joint clock moved backwards"
    else:
        status = "joint timestamps sampled"
    return dict(delta, status=status, advancing=sum(end > start for start, end in pairs),
                unchanged=sum(end == start for start, end in pairs),
                regressed=sum(end < start for start, end in pairs))


def main():
    import xrobotoolkit_sdk as sdk

    required = ("get_stream_diagnostics", "get_body_parse_counts", "get_body_joints_timestamp")
    if any(not hasattr(sdk, name) for name in required):
        raise SystemExit("This example needs the instrumented Python bindings. See README.md.")
    sdk.init()
    try:
        previous = snapshot(sdk)
        for _ in range(5):
            time.sleep(1)
            current = snapshot(sdk)
            print(compare(previous, current))
            previous = current
    finally:
        sdk.close()


if __name__ == "__main__":
    main()
