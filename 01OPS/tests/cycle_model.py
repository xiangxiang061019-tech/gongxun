"""Deterministic instruction accounting, independent of Unicorn and Capstone.

These weights are a cost model. They are not DWT measurements or WCET.
Changing a weight requires regenerating and reviewing the trace report.
"""
WEIGHTS = {"instructions": 1, "memory_ops": 1, "long_products": 1,
           "multi_registers": 1, "divisions": 10, "system_ops": 2,
           "nonsequential": 2, "second_words": 0}


INSTRUCTION = tuple(WEIGHTS).index("instructions")
REDIRECT = tuple(WEIGHTS).index("nonsequential")


def summarize(counts):
    data = dict(zip(WEIGHTS, counts, strict=True))
    if not all(isinstance(x, int) and x >= 0 for x in data.values()):
        raise ValueError("invalid instruction profile")
    cycles = sum(data[k]*v for k, v in WEIGHTS.items())
    # Sensitivity only. Charge an extra cycle for the second data word of
    # LDRD/STRD and for division, and two extra for each long multiply.
    heavier = cycles + data["second_words"] + data["divisions"] + 2*data["long_products"]
    return {"instructions": data.pop("instructions"), "events": data,
            "weighted_cycles": cycles, "us_at_72mhz": round(cycles/72, 3),
            "sensitivity_cycles": heavier}


def recalculate(row):
    return summarize([row["instructions"]]+[row["events"][k] for k in list(WEIGHTS)[1:]])
