"""Design schema, stable entity IDs and the check pipeline for the workbench."""

__all__ = ["Model"]


def __getattr__(name: str):
    # `Model` loads the geometry kernel, which takes seconds; commands that need no geometry skip it.
    if name == "Model":
        from tcad.model import Model

        return Model
    raise AttributeError(f"module 'tcad' has no attribute {name!r}")
