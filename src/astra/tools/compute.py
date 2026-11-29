"""Slide rule: orbital mechanics, rocket equation, transfers, maneuver planning, terrain.

The pure calculators (``needs_game=False``) read body constants live from kRPC whenever the game
answers and otherwise from the cache at ``CONFIG.cache_dir/bodies.json``, which every live read
refreshes; each result says which it used. Per-body maximum terrain lives in
``CONFIG.cache_dir/terrain.json``, shared with observe.body_info. The maneuver planners and the node search read the active
vessel live and ask KSP's own patched-conic solver what a burn would do through ONE temporary
maneuver node that is always removed again, with the game paused while they work. Nothing here leaves
a node behind: the crew places real nodes with node_create.

Every mission-level number (altitudes, tolerances, margins, what to minimize) is an argument.

The implementation lives in :mod:`astra.tools.slide_rule` (bodies, basic, vehicle, planning,
node_search, transfer, terrain); this module is the facade that re-exports it, so
``astra.tools.compute`` keeps working as the tool group's import path.
"""

from astra.tools.slide_rule import *  # noqa: F401,F403  (the re-exported surface)
from astra.tools.slide_rule import __all__ as __all__  # noqa: F401
