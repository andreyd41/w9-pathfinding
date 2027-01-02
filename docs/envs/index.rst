Environments
=============

In w9-pathfinding, an environment represents the world or space in which agents
move and paths are found. In simple terms, an environment is a collection of nodes and edges,
where each node is a possible location and each edge defines the cost
to move between nodes. This library includes several types of environments:

.. toctree::
   :maxdepth: 1

   Graph
   Grid
   Grid3D
   HexGrid

One of the most powerful features of w9-pathfinding is its environment polymorphism.
All pathfinding and MAPF (Multi-Agent Pathfinding) algorithms operate independently
of the internal structure of the environment. Whether it's a graph, 2D/3D grid, or hex map —
whether it's weighted or not — if it behaves like a collection of nodes and edges, it just works.

This design enables:

- Reusability: All algorithms can be reused across different environments without modification.
- Decoupling: Algorithms focus purely on pathfinding logic and don't depend on specific
  map implementations.
- Extensibility: New environment types can be added with minimal effort.

As long as the environment implements a simple C++ interface, it becomes a fully compatible
component of the pathfinding ecosystem. This means you can define your own environment
type, implement the required methods, and immediately use the full power of the pathfinding
and MAPF algorithms provided by this library.

.. dropdown:: Environment interface in C++

    Internally, environments in the C++ backend are represented as collections of nodes,
    each identified by an integer node_id from 0 to size() - 1.

    To make an environment compatible with the system, you need
    to implement the following methods:

    - **size**

      .. code-block:: c++

        size_t size();

      Returns the total number of nodes in the environment.

    - **neighbors**

      .. code-block:: c++

        std::span<const Neighbor> neighbors(
            int node, NeighborBuffer& buffer,
            bool reversed = false, bool include_self = false
        ) const override;

      Clear ``buffer``, fill it with ``(neighbor_id, edge_cost)`` pairs for ``node``,
      and return a read-only view of the entire buffer. The view remains valid until
      the caller reuses or destroys the buffer.

      * ``node`` is the ID of the node whose neighbors are requested.
      * ``buffer`` is a reusable ``std::vector<Neighbor>`` supplied by the caller.
        Each ``Neighbor`` is a ``std::pair<int, double>``.
      * If ``reversed`` is true, traverse edges in the opposite direction, keeping
        their original costs.
      * If ``include_self`` is true, include a self-loop if one exists. This allows
        an agent to wait in place.

    - **has_heuristic**

      .. code-block:: c++

        bool has_heuristic();

      Indicates whether the environment provides a heuristic function (`estimate_distance`).
      This is used to determine whether A*-like algorithms can be applied.

    - **estimate_distance**

      .. code-block:: c++

        double estimate_distance(int n1, int n2);

      Returns an estimate (a lower bound) of the minimal cost between two nodes.
      This function is typically used as a heuristic in A*-like search algorithms.
