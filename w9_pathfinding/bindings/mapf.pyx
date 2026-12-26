# distutils: language = c++

from functools import wraps
from libcpp cimport bool
from libcpp.vector cimport vector
from cython.operator cimport dereference

from w9_pathfinding.bindings cimport cdefs
from w9_pathfinding.bindings.envs cimport _Env


cdef class ReservationTable:
    """
    Data structure to manage dynamic obstacles.

    Can be used to simulate obstacles that move along a known path or
    agents with precomputed paths.

    Parameters
    ----------
    env : Environment
        The environment (graph or grid).
    """

    cdef cdefs.ReservationTable* _obj
    cdef readonly _Env env

    def __cinit__(self, _Env env):
        cdef int env_size = env.size

        self.env = env
        self._obj = new cdefs.ReservationTable(env_size)

    def __dealloc__(self):
        del self._obj

    def __repr__(self):
        return f"ReservationTable(env={self.env})"

    def is_reserved(self, int time, node):
        """
        Check if a node is reserved at a given time.

        Parameters
        ----------
        time : int
            The time step to query.
        node : node
            The node to check

        Returns
        -------
        bool
            True if the node is reserved at the given time.

        Raises
        ------
        ValueError
            If `node` is not a valid node in the environment.
        """
        cdef int node_id = self.env._node_mapper.to_id(node)
        return self._obj.is_reserved(time, node_id)

    def is_edge_reserved(self, int time, n1, n2):
        """
        Check if moving from node `n1` to `n2` is reserved at a given time.

        Parameters
        ----------
        time : int
            The time step of the movement.
        n1 : node
            The start node of the edge.
        n2 : node
            The end node of the edge.

        Returns
        -------
        bool
            True if the edge is reserved at the given time.

        Raises
        ------
        ValueError
            If either `n1` or `n2` is not a valid node in the environment.
        """
        cdef int n1_id = self.env._node_mapper.to_id(n1)
        cdef int n2_id = self.env._node_mapper.to_id(n2)
        return self._obj.is_reserved_edge(time, n1_id, n2_id)

    def add_path(
        self,
        path,
        int start_time=0,
        bool reserve_destination=False,
    ):
        """
        Reserve all nodes along a given path starting at a specified time.
        If edge_collision is enabled in the environment, this method will
        also reserve edges along the path.

        Parameters
        ----------
        path : List[node]
            The list of nodes representing the path.
        start_time : int, default 0
            The time step at which the path starts.
        reserve_destination : bool, default False
            If True, the destination node remains reserved after arrival.

        Raises
        ------
        ValueError
            If any node in the path is not a valid node in the environment.
        """
        cdef vector[int] node_ids = self.env._node_mapper.to_ids(path)
        self._obj.add_path(start_time, node_ids, reserve_destination, self.env.edge_collision)

    def add_vertex_constraint(self, int time, node, bool permanent=False):
        """
        Add a vertex constraint to block access to a node at a specific time.

        Parameters
        ----------
        time : int
            The time step at which the node should be blocked.
        node : node
            The node to constrain.
        permanent : bool, default False
            If True, the node is permanently blocked from `time` onward.

        Raises
        ------
        ValueError
            If `node` is not a valid node in the environment.
        """
        cdef int node_id = self.env._node_mapper.to_id(node)
        if not permanent:
            self._obj.add_vertex_constraint(time, node_id)
        else:
            self._obj.add_semi_static_constraint(time, node_id)

    def add_edge_constraint(self, int time, n1, n2):
        """
        Add a constraint that prevents movement along a specific edge at a given time.

        Parameters
        ----------
        time : int
            The time step of the movement.
        n1 : node
            The starting node of the edge.
        n2 : node
            The ending node of the edge.

        Raises
        ------
        ValueError
            If either `n1` or `n2` is not a valid node in the environment.
        """
        cdef int n1_id, n2_id
        n1_id = self.env._node_mapper.to_id(n1)
        n2_id = self.env._node_mapper.to_id(n2)
        self._obj.add_edge_constraint(time, n1_id, n2_id)

    def __copy__(self):
        rt = ReservationTable(self.env)
        rt._obj = new cdefs.ReservationTable(dereference(self._obj))
        return rt


def _pathfinding(func):
    @wraps(func)
    def wrap(finder, start, goal, **kwargs):
        map = finder.env._node_mapper
        start = map.to_id(start)
        goal = map.to_id(goal)
        path = map.from_ids(func(finder, start, goal, **kwargs))
        return path

    return wrap


def _mapf(func):
    @wraps(func)
    def wrap(finder, starts, goals, **kwargs):
        if len(starts) != len(goals):
            raise ValueError("The lengths of `starts` and `goals` must be the same.")

        map = finder.env._node_mapper
        starts = map.to_ids(starts)
        goals = map.to_ids(goals)
        paths = [map.from_ids(p) for p in func(finder, starts, goals, **kwargs)]
        return paths

    return wrap


cdef class SpaceTimeAStar:
    """
    A space-time A* planner for dynamic pathfinding.

    The planner computes collision-free paths for a single agent in environments
    with known dynamic obstacles.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.
    """

    cdef cdefs.SpaceTimeAStar* _obj
    cdef readonly _Env env

    def __cinit__(self, _Env env):
        self.env = env
        self._obj = new cdefs.SpaceTimeAStar(env._baseobj)

    def __dealloc__(self):
        del self._obj

    cdef cdefs.ReservationTable* _to_crt(self, ReservationTable reservation_table):
        cdef cdefs.ReservationTable* crt
        if reservation_table is None:
            crt = NULL
        else:
            assert(reservation_table.env == self.env)
            crt = reservation_table._obj
        return crt

    def find_path(
        self,
        start,
        goal,
        int max_length=100,
        ReservationTable reservation_table=None,
    ):
        """
        Finds an optimal path from start to goal, constrained by a maximum path length.

        Guarantees persistent goal safety: once the agent reaches the goal, it can
        remain there indefinitely without future collisions.

        Note: There may exist a lower-cost path with a length greater than `max_length`.
        This function only considers paths of length ≤ `max_length`.

        Parameters
        ----------
        start : node
            The starting node.
        goal : node
            The goal node.
        max_length : int, default=100
            Maximum allowed path length (number of time steps).
        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        path : list[node]
            A list of nodes representing the path.
            Returns an empty list if no valid path is found.
        """

        return self.find_path_with_length_limit(
            start,
            goal,
            max_length=max_length,
            stay_at_goal=True,
            reservation_table=reservation_table,
        )

    @_pathfinding
    def find_path_with_length_limit(
        self,
        start,
        goal,
        int max_length,
        bool stay_at_goal=True,
        ReservationTable reservation_table=None,
    ):
        """
        Finds an optimal path from start to goal, constrained by a maximum path length.

        Note: There may exist a lower-cost path with a length greater than `max_length`
        This function only considers paths of length ≤ `max_length`.

        Parameters
        ----------
        start : node
            The starting node.
        goal : node
            The goal node.
        max_length : int
            Maximum number of time steps (path length) allowed
        stay_at_goal : bool, default=True
            If True, the agent must remain safely at the goal after arrival.
            If False, the agent disappears upon reaching the goal.
        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        path : list[node]
            A list of nodes representing the path.
            Returns an empty list if no valid path is found.
        """

        cdef cdefs.ReservationTable* crt = self._to_crt(reservation_table)
        cdef int min_terminal_time = 0
        if stay_at_goal and crt != NULL:
            if crt.get_semi_static_constraints().count(goal):
                return []
            min_terminal_time = crt.last_time_reserved(goal)

        return self._obj.find_path_with_length_limit(
            start,
            goal,
            max_length,
            crt,
            NULL,
            min_terminal_time
        )

    @_pathfinding
    def find_path_with_exact_length(
        self,
        start,
        goal,
        int length,
        ReservationTable reservation_table=None,
    ):
        """
        Finds an optimal collision-free path from start to goal with an exact number of steps.

        It is useful for tightly synchronized planning where arrival time is fixed.

        The agent is assumed to disappear immediately upon reaching the goal; no further
        collision checks are performed at the goal after arrival.

        Parameters
        ----------
        start : node
            The starting node.
        goal : node
            The goal node.
        length : int
            Required number of time steps for the path
        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        path : list[node]
            A list of nodes representing the path.
            Returns an empty list if no valid path is found.
        """

        return self._obj.find_path_with_exact_length(
            start,
            goal,
            length,
            self._to_crt(reservation_table),
        )

    @_pathfinding
    def find_path_with_depth_limit(
        self,
        start,
        goal,
        int search_depth=100,
        bool stay_at_goal=True,
        ReservationTable reservation_table=None,
    ):
        """
        Performs A* search with a limited planning depth, returning partial paths when needed.

        This function explores the space-time environment up to `search_depth` time steps. If a full
        path to the goal is found within that depth, it is returned. Otherwise,
        a partial path is returned.

        A path using the full search depth may be partial even if it ends at the goal.

        This method is particularly useful in scenarios where the environment may change in
        the near future — for example, in WHCA*-like algorithms or rolling-horizon planning —
        where computing the full path is unnecessary or even wasteful.

        Parameters
        ----------
        start : node
            The starting node.
        goal : node
            The goal node.
        search_depth : int, default=100
            Maximum number of time steps the planner is allowed to search
        stay_at_goal : bool, default=True
            If True, full paths ensure safety at the goal for all future steps.
            Partial paths do not imply safety after their final time step.
        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        path : list[node]
            A list of nodes representing the path.
            Returns an empty list if no valid path is found.
        """

        cdef cdefs.ReservationTable* crt = self._to_crt(reservation_table)
        cdef int min_terminal_time = 0
        if stay_at_goal and crt != NULL:
            min_terminal_time = crt.last_time_reserved(goal)
            if crt.get_semi_static_constraints().count(goal):
                # No full path can stay here; keep searching for a partial path.
                min_terminal_time = max(min_terminal_time, search_depth)

        return self._obj.find_path_with_depth_limit(
            start,
            goal,
            search_depth,
            crt,
            NULL,
            min_terminal_time
        )


cdef class ResumableSpaceTimeDijkstra:
    """
    Space-time version of Resumable Dijkstra's algorithm.

    This class performs a single-source Dijkstra traversal in a time-expanded
    graph starting from `(start_node, 0)`. It supports dynamic obstacles via
    a `ReservationTable`, and allows querying shortest-path distances and paths
    to nodes at specific times.

    Unlike standard Dijkstra's algorithm, results are cached and reused
    efficiently for multiple distance/path queries without re-running the
    full search. Editing the environment or reservation table restarts the
    search on the next query.

    It guarantees to find the optimal path in any environment.

    The search only considers states `(node, t)` where `t <= time_horizon`.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.

    start_node : node
        The source node. The search starts from `(start_node, 0)`.

    reservation_table : ReservationTable, optional
        Dynamic obstacles.

    time_horizon : int, default=100
        Maximum time step considered by the search. States with time greater
        than `time_horizon` are not explored.

    Raises
    ------
    ValueError
        If `start_node` is not a valid node in the environment.
    """

    cdef cdefs.ResumableSpaceTimeDijkstra* _obj
    cdef readonly _Env env
    cdef ReservationTable _reservation_table

    def __cinit__(
        self,
        _Env env,
        start_node,
        ReservationTable reservation_table=None,
        int time_horizon=100,
    ):
        self.env = env
        self._reservation_table = reservation_table
        start = self.env._node_mapper.to_id(start_node)
        self._obj = new cdefs.ResumableSpaceTimeDijkstra(
            env._baseobj,
            start,
            time_horizon,
            self._to_crt(reservation_table),
        )

    cdef cdefs.ReservationTable* _to_crt(self, ReservationTable reservation_table):
        cdef cdefs.ReservationTable* crt
        if reservation_table is None:
            crt = NULL
        else:
            assert(reservation_table.env == self.env)
            crt = reservation_table._obj
        return crt

    def __repr__(self):
        return f"{self.__class__.__name__}(graph={self.graph}, start_node={self.start_node})"

    def __dealloc__(self):
        del self._obj

    @property
    def start_node(self):
        """
        The current start node for the search.

        This is the node from which all paths and distances are computed,
        starting at time `t = 0`.

        You can get or set this property. Setting a new start node will
        reset internal state and rerun Dijkstra's algorithm in the next query.
        """
        node_id = self._obj.start_node()
        return self.env._node_mapper.from_id(node_id)

    @start_node.setter
    def start_node(self, start_node):
        """
        Set a new start node for the Dijkstra's traversal.
        """
        node_id = self.env._node_mapper.to_id(start_node)
        self._obj.set_start_node(node_id)

    def distance(self, node, time=None):
        """
        Get the shortest-path cost from `(start_node, 0)` to the given node.

        Parameters
        ----------
        node : node
            The target node.

        time : int, optional
            The arrival time. If provided, returns the cost to reach
            `(node, time)`. If `None`, returns the minimum cost to reach
            the node at any time `t <= time_horizon`.

        Returns
        -------
        float
            The minimum cost from `(start_node, 0)` to the target.
            Returns `float('inf')` if the node is unreachable.

        Raises
        ------
        ValueError
            If `node` is not a valid node in the environment.
        """
        if time is None:
            time = -1
        else:
            assert time >= 0
        node_id = self.env._node_mapper.to_id(node)
        d = self._obj.distance(node_id, time)
        return d if d >= 0 else float("inf")

    def find_path(self, node, time=None):
        """
        Find the optimal path from `(start_node, 0)` to the given node.

        Parameters
        ----------
        node : node
            The target node.

        time : int, optional
            The arrival time. If provided, returns a path that reaches
            `(node, time)`. If `None`, returns the optimal path reaching
            the node at any time `t <= time_horizon`.

        Returns
        -------
        list[node]
            A list of nodes representing the optimal path.
            If a path is found, the list starts with `start_node`
            and ends with `node`. Returns an empty list if the node
            is unreachable.

        Raises
        ------
        ValueError
            If `node` is not a valid node in the environment.
        """

        if time is None:
            time = -1
        else:
            assert time >= 0
        node_id = self.env._node_mapper.to_id(node)
        path = self._obj.find_path(node_id, time)
        path = self.env._node_mapper.from_ids(path)
        return path


cdef class _AbsMAPF():
    """
    Abstract base class for multi-agent pathfinding algorithms
    """

    cdef cdefs.AbsMAPF* _baseobj
    cdef readonly _Env env

    def __cinit__(self):
        pass

    def __repr__(self):
        return f"{self.__class__.__name__}(env={self.env})"

    @staticmethod
    def _to_cpp_seed(seed):
        """
        Convert a Python seed value to the C++ representation.
        """
        if seed is None:
            return -1
        if not isinstance(seed, int):
            raise TypeError("Seed must be an integer or None")
        if seed < 0:
            raise ValueError("Seed must be None or a non-negative integer")
        return seed

    cdef cdefs.ReservationTable* _to_crt(self, ReservationTable reservation_table):
        """
        Convert a Python ReservationTable into a C++ object pointer,
        or `NULL` if no reservation table is provided.
        """
        cdef cdefs.ReservationTable* crt
        if reservation_table is None:
            crt = NULL
        else:
            assert(reservation_table.env == self.env)
            crt = reservation_table._obj
        return crt

    @_mapf
    def mapf(self, vector[int] starts, vector[int] goals):
        """
        Solve the Multi-Agent Pathfinding (MAPF) problem .

        This method finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        """
        return self._baseobj.mapf(starts, goals)


cdef class HCAStar(_AbsMAPF):
    """
    Hierarchical Cooperative A* (HCA*) algorithm for multi-agent pathfinding.

    HCA* plans paths for each agent individually using
    :class:`~w9_pathfinding.mapf.SpaceTimeAStar`, while avoiding collisions
    with previously planned agents by reserving their space-time paths.

    This algorithm is neither optimal nor complete, but it is fast and often
    works well in practice.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.

    References
    ----------
    Silver, D. 2005. Cooperative pathfinding. In AIIDE, 117-122.
    """

    cdef cdefs.HCAStar* _obj

    def __cinit__(self, _Env env):
        self.env = env
        self._obj = new cdefs.HCAStar(env._baseobj)
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            self._to_crt(reservation_table),
        )


cdef class WHCAStar(_AbsMAPF):
    """
    Windowed Hierarchical Cooperative A* (WHCA*) for multi-agent pathfinding.

    WHCA* improves upon HCA* by introducing a fixed time window for planning.
    Within this window, it plans paths for each agent individually using
    :class:`~w9_pathfinding.mapf.SpaceTimeAStar`, while avoiding collisions
    with other agents.

    This algorithm is neither optimal nor complete, but it is fast and often
    works well in practice.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.

    References
    ----------
    Silver, D. 2005. Cooperative pathfinding. In AIIDE, 117-122.
    """

    cdef cdefs.WHCAStar* _obj

    def __cinit__(self, _Env env):
        self.env = env
        self._obj = new cdefs.WHCAStar(env._baseobj)
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        int window_size=16,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        window_size : int, default=16
            Time window size for path planning.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            window_size,
            self._to_crt(reservation_table),
        )


cdef class CBS(_AbsMAPF):
    """
    Conflict-Based Search (CBS) algorithm for multi-agent pathfinding.

    CBS is a two-level search algorithm that finds optimal, collision-free paths
    for multiple agents by incrementally resolving conflicts between them.

    1. High-level search — Constructs a Constraint Tree (CT), where each node represents
       a set of constraints and corresponding agent paths. The root node has no constraints.
       The algorithm then performs a Best-First Search over this tree, prioritizing
       nodes by their Sum-of-Costs (SoC) — the total cost of all agents' current paths.

    2. Low-level search - For each high-level CT node, the algorithm finds a path
       for each individual agent using :class:`~w9_pathfinding.mapf.SpaceTimeAStar`,
       respecting all constraints associated with that CT node. If a conflict is
       detected between agents' paths, the node is expanded by branching on the
       conflicting agents and adding new constraints to avoid the collision.

    This algorithm is **optimal and complete** — it is guaranteed to find a solution
    if one exists, and the solution will be optimal with respect to the Sum-of-Costs
    objective (i.e., the total cost across all agents' paths).

    While CBS is relatively fast in practice, especially in sparse environments,
    performance may degrade in large environments or with many agents.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.
    seed : int, optional, default None
        Seed for the solver's internal random number generator. Setting the seed
        makes the results reproducible for the same input.

        The seed only affects the solver behavior when `disjoint_splitting=True`.

    References
    ----------
    - Sharon et al. 2012 Conflict-Based Search For Optimal Multi-Agent Path Finding
    - Li et al. 2019 Disjoint Splitting for Multi-Agent Path Finding with Conflict-Based Search
    """

    cdef cdefs.CBS* _obj

    def __cinit__(self, _Env env, seed=None):
        self.env = env
        self._obj = new cdefs.CBS(env._baseobj, self._to_cpp_seed(seed))
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @property
    def num_generated_nodes(self) -> int:
        """
        Total number of Constraint Tree (CT) nodes generated during the last search.
        """
        return self._obj.num_generated_nodes

    @property
    def num_closed_nodes(self) -> int:
        """
        Number of Constraint Tree (CT) nodes expanded (processed) during the last search.
        """
        return self._obj.num_closed_nodes

    def set_seed(self, seed) -> None:
        """
        Reset the seed for the solver's random number generator.

        The seed only affects the solver behavior when `disjoint_splitting=True`.

        Parameters
        ----------
        seed : int or None
            Non-negative integer for reproducible results, or None to use
            nondeterministic behavior.
        """
        self._obj.set_seed(self._to_cpp_seed(seed))

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        double max_time=1,
        bool disjoint_splitting=True,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        max_time : float, default=1.0
            The maximum amount of time (in seconds) allowed for the solver to find a solution.
            If the time limit is exceeded, a `RuntimeError` is raised.

        disjoint_splitting : bool, default=True
            If `True`, enables disjoint splitting to improve CBS efficiency and performance.
            If `False`, standard collision splitting is used.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        RuntimeError
            If no solution is found within the time constraint.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            max_time,
            disjoint_splitting,
            self._to_crt(reservation_table),
        )


cdef class GCBS(_AbsMAPF):
    """
    Greedy Conflict-Based Search (GCBS) algorithm for multi-agent pathfinding.

    GCBS uses the two-level search framework of :class:`~w9_pathfinding.mapf.CBS`.

    1. High-level search. Performs a best-first search over the Constraint Tree (CT),
    prioritizing nodes with fewer conflicting agent pairs.

    2. Low-level search. The same as in CBS. Uses
    :class:`~w9_pathfinding.mapf.SpaceTimeAStar` to plan individual paths that
    satisfy the constraints at each CT node.

    This algorithm is **complete, but not optimal**. GCBS often finds a
    solution faster than CBS.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.
    seed : int, optional, default None
        Seed for the solver's internal random number generator. Setting the seed
        makes the results reproducible for the same input.

        The seed only affects the solver behavior when `disjoint_splitting=True`.

    References
    ----------
    - Barer et al. 2014 Sub-optimal Variants of the Conflict-Based Search Algorithm
      for the Multi-Agent Pathfinding Problem
    """

    cdef cdefs.GCBS* _obj

    def __cinit__(self, _Env env, seed=None):
        self.env = env
        self._obj = new cdefs.GCBS(env._baseobj, self._to_cpp_seed(seed))
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @property
    def num_generated_nodes(self) -> int:
        """
        Total number of Constraint Tree (CT) nodes generated during the last search.
        """
        return self._obj.num_generated_nodes

    @property
    def num_closed_nodes(self) -> int:
        """
        Number of Constraint Tree (CT) nodes expanded (processed) during the last search.
        """
        return self._obj.num_closed_nodes

    def set_seed(self, seed) -> None:
        """
        Reset the seed for the solver's random number generator.

        The seed only affects the solver behavior when `disjoint_splitting=True`.

        Parameters
        ----------
        seed : int or None
            Non-negative integer for reproducible results, or None to use
            nondeterministic behavior.
        """
        self._obj.set_seed(self._to_cpp_seed(seed))

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        double max_time=1,
        bool disjoint_splitting=True,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        max_time : float, default=1.0
            The maximum amount of time (in seconds) allowed for the solver to find a solution.
            If the time limit is exceeded, a `RuntimeError` is raised.

        disjoint_splitting : bool, default=True
            If `True`, enables disjoint splitting to improve GCBS efficiency and performance.
            If `False`, standard collision splitting is used.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        RuntimeError
            If no solution is found within the time constraint.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            max_time,
            disjoint_splitting,
            self._to_crt(reservation_table),
        )


cdef class ICTS(_AbsMAPF):
    """
    Increasing Cost Tree Search (ICTS) algorithm for multi-agent pathfinding.

    ICTS is a two-level search algorithm that explores combinations of path costs
    to find collision-free solutions.

    1. High-level search - Performs a top-down search over combinations of
       individual path costs, forming an Increasing Cost Tree (ICT). The root of the tree
       represents the minimal possible path costs for each agent.

    2. Low-level search - For each high-level node, attempts to build a valid
       joint plan using Multi-value Decision Diagrams (MDDs) to ensure that the agents'
       paths do not conflict.

    This algorithm is **complete** — it is guaranteed to find a solution if one exists.
    It is also **optimal** with respect to the Sum-of-Costs objective, but only
    in unweighted environments (i.e. where all edges have equal cost). In weighted environments,
    it may still find valid solutions, but they are not guaranteed to be optimal.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.

    References
    ----------
    Sharon, G., Stern, R., Goldenberg, M., Felner, A.: The increasing cost tree search
    for optimal multi-agent pathfinding. Artificial Intelligence 195, 470-495 (2013)
    """
    cdef cdefs.ICTS* _obj

    def __cinit__(self, _Env env):
        self.env = env
        self._obj = new cdefs.ICTS(env._baseobj)
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @property
    def num_generated_nodes(self) -> int:
        """
        Total number of Increasing Cost Tree (ICT) nodes generated during the last search.
        """
        return self._obj.num_generated_nodes

    @property
    def num_closed_nodes(self):
        """
        Number of Constraint Tree (CT) nodes expanded (processed) during the last search.
        """
        return self._obj.num_closed_nodes

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        double max_time=1,
        bool ict_pruning=True,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        max_time : float, default=1.0
            The maximum amount of time (in seconds) allowed for the solver to find a solution.
            If the time limit is exceeded, a `RuntimeError` is raised.

        ict_pruning : bool, default=True
            If `True`, enables enhanced pairwise pruning.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        RuntimeError
            If no solution is found within the time constraint.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            max_time,
            ict_pruning,
            self._to_crt(reservation_table),
        )


cdef class MultiAgentAStar(_AbsMAPF):
    """
    Multi-Agent A* (MAA*) algorithm for multi-agent pathfinding.

    This algorithm performs a joint search in the combined state space of all agents,
    treating the multi-agent configuration as a single search node.

    It is **optimal and complete** — it is guaranteed to find a solution
    if one exists, and the solution will be optimal with respect to the Sum-of-Costs
    objective (i.e., the total cost across all agents' paths).

    This algorithm typically scales poorly due to the size of the joint state space.
    Can be suitable only for a small number of agents or simple environments.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.

    References
    ----------
    Standley, T.S.: Finding optimal solutions to cooperative pathfinding problems.
    In: AAAI Conference on Artificial Intelligence. pp. 173-178 (2010)
    """
    cdef cdefs.MultiAgentAStar* _obj

    def __cinit__(self, _Env env):
        self.env = env
        self._obj = new cdefs.MultiAgentAStar(env._baseobj)
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        double max_time=1,
        bool operator_decomposition=True,
        ReservationTable reservation_table=None,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            A list of start nodes, one per agent.

        goals : list[node]
            A list of goal nodes, one per agent. Must be the same length as `starts`.

        max_length : int, default=100
            The maximum allowed length of any individual agent's path.

        max_time : float, default=1.0
            The maximum amount of time (in seconds) allowed the solver to find a solution.
            If the time limit is exceeded, a `RuntimeError` is raised.

        operator_decomposition : bool, default=True
            If `True`, enables Operator Decomposition to reduce branching in joint space.

        reservation_table : ReservationTable, optional
            Dynamic obstacles.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        RuntimeError
            If no solution is found within the time constraint.
        """
        return self._obj.mapf(
            starts,
            goals,
            max_length,
            max_time,
            operator_decomposition,
            self._to_crt(reservation_table),
        )


cdef class PIBT(_AbsMAPF):
    """
    Priority Inheritance with Backtracking (PIBT) for multi-agent pathfinding.

    PIBT plans one timestep at a time in a static environment. A blocking agent
    temporarily inherits the priority of the agent trying to move into its node.
    If the blocking agent cannot move aside, the requesting agent tries another move.

    PIBT allows agents to wait at any node, even if the environment forbids
    waiting there.

    This algorithm is neither optimal nor complete.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.
    seed : int or None, default None
        A non-negative integer sets the initial random state for reproducible
        results. None uses nondeterministic seeding.

    References
    ----------
    Okumura et al. 2022. Priority Inheritance with Backtracking for Iterative
    Multi-agent Path Finding. Artificial Intelligence (AIJ).
    """

    cdef cdefs.PIBT* _obj

    def __cinit__(self, _Env env not None, seed=None):
        self.env = env
        self._obj = new cdefs.PIBT(env._baseobj, self._to_cpp_seed(seed))
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    def set_seed(self, seed) -> None:
        """
        Reset the seed for the solver's random number generator.

        The seed only affects the solver behavior when `disjoint_splitting=True`.

        Parameters
        ----------
        seed : int or None
            Non-negative integer for reproducible results, or None to use
            nondeterministic behavior.
        """
        self._obj.set_seed(self._to_cpp_seed(seed))

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
    ):
        """
        Finds non-colliding paths for all agents from their respective
        start nodes to goal nodes. The result is a list of individual paths — one
        per agent.

        Parameters
        ----------
        starts : list[node]
            Start nodes, one per agent.
        goals : list[node]
            Goal nodes, one per agent. Must be the same length as `starts`.
        max_length : int, default=100
            Maximum number of timesteps to plan.

        Returns
        -------
        list[list[node]]
            A list of paths, one per agent.
            If no collision-free paths are found, returns an empty list.

        Raises
        ------
        ValueError
            If the number of `starts` and `goals` is different, or if any node is invalid.
        """
        return self._obj.mapf(starts, goals, max_length)


cdef class LaCAM(_AbsMAPF):
    """
    Lazy Constraints Addition search for Multi-agent pathfinding.

    LaCAM uses two levels of search to find collision-free paths for all agents.

    1. High-level search - LaCAM performs a depth-first search over configurations,
       where each configuration gives all agents' positions at one timestep.
       It generates successors lazily, requesting one at a time from the low-level
       search. If it reaches a dead end, it backtracks to try another successor.

    2. Low-level search - For each configuration, LaCAM explores a constraint
       tree breadth-first. A constraint specifies which node an agent must occupy
       at the next timestep. Each child in the constraint tree inherits its
       parent's constraints and adds one for another agent.
       :class:`~w9_pathfinding.mapf.PIBT` plans the remaining agents' moves.

    LaCAM allows agents to wait at any node, even if the environment forbids
    waiting there.

    This algorithm is **complete, but not optimal**.

    Parameters
    ----------
    env : Environment
        The environment in which to search for paths.
    seed : int or None, default None
        A non-negative integer for reproducible results. None uses
        nondeterministic seeding.

    References
    ----------
    Okumura, K. 2023. LaCAM: Search-Based Algorithm for Quick Multi-Agent
    Pathfinding. AAAI Conference on Artificial Intelligence.
    """

    cdef cdefs.LaCAM* _obj

    def __cinit__(self, _Env env not None, seed=None):
        self.env = env
        self._obj = new cdefs.LaCAM(env._baseobj, self._to_cpp_seed(seed))
        self._baseobj = self._obj

    def __dealloc__(self):
        del self._obj

    def set_seed(self, seed) -> None:
        """
        Reset the solver's random number generator.

        Parameters
        ----------
        seed : int or None
            A non-negative integer for reproducible results, or None for
            nondeterministic seeding.
        """
        self._obj.set_seed(self._to_cpp_seed(seed))

    @_mapf
    def mapf(
        self,
        vector[int] starts,
        vector[int] goals,
        int max_length=100,
        double max_time=1,
    ):
        """
        Find collision-free paths for all agents within the time and length limits.

        Parameters
        ----------
        starts : list[node]
            Start nodes, one per agent.
        goals : list[node]
            Goal nodes in the same order as `starts`.
        max_length : int, default=100
            Maximum number of timesteps to plan.
        max_time : float, default=1.0
            Maximum search time in seconds.

        Returns
        -------
        list[list[node]]
            One path per agent, or an empty list if no solution is found.

        Raises
        ------
        ValueError
            If `starts` and `goals` differ in length or any node is invalid.
        RuntimeError
            If the search exceeds `max_time`.
        """
        return self._obj.mapf(starts, goals, max_length, max_time)
