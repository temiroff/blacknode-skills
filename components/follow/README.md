# Follow

The Follow component provides reusable visual-follow and calibrated
leader/follower skills. Leader/follower motion remains disarmed until the
operator authorizes it and the owning controller validates calibration,
freshness, limits, and released-leader state.

Its operator dashboard renders every mapped joint in a compact table. The
Blacknode operator panel limits the dashboard height and scrolls the joint
table vertically when the available window cannot show every row.

Node sources for this component belong in this folder. Until they move here,
nodes claim the component inline:

    @node(name="MyNode", component="follow", ...)

Once sources live here, declare the folder in `blacknode-package.toml`:

    [components.follow]
    nodes = ["components/follow/nodes"]

and the inline `component=` argument can be dropped — the loader infers it
from the directory.
