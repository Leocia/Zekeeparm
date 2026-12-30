"""Format numeric values in example logs."""

import re


def format_log(message: str, full_precision: bool) -> str:
    if full_precision:
        return message
    return re.sub(
        r"(?<![\w.])-?(?:\d+\.\d+(?:[eE][+-]?\d+)?|\d+[eE][+-]?\d+)",
        lambda match: f"{float(match[0]):.2f}".replace("-0.00", "0.00"),
        message,
    )
