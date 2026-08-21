"""Small tqdm-safe operator log helper for live ROKAE HIL terminals."""

from tqdm import tqdm


def format_operator_log(role, event, message):
    """Return one consistently labeled, indented operator-facing block."""
    body = str(message).replace("\n", "\n  ")
    return f"[{str(role).upper()}][{str(event).upper()}]\n  {body}"


def operator_log(role, event, message):
    """Write an isolated event block without corrupting an active tqdm bar."""
    tqdm.write(f"\n{format_operator_log(role, event, message)}")
