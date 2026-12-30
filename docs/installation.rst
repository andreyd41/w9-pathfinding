Installation
============

w9-pathfinding requires **Python 3.10 or later**.

PyPI
----

Use pip to install the latest release from
`PyPI <https://pypi.org/project/w9-pathfinding/>`_.

.. code-block:: bash

   python -m pip install w9-pathfinding

Source
------

Installing from source requires a compiler that supports **C++20**.

**Linux (Debian or Ubuntu)**

.. code-block:: bash

   sudo apt install build-essential python3-dev

**Windows**

Install `Visual Studio Build Tools <https://visualstudio.microsoft.com/visual-cpp-build-tools/>`_
and select the **Desktop development with C++** workload.

**macOS**

.. code-block:: bash

   xcode-select --install

Clone the repository and enter the project directory.

.. code-block:: bash

   git clone https://github.com/andreyd41/w9-pathfinding.git
   cd w9-pathfinding

To install the package from your local copy, run

.. code-block:: bash

   python -m pip install .

For development, use an editable install with the development dependencies
instead.

.. code-block:: bash

   python -m pip install -e ".[dev]"

Python edits take effect without reinstalling. After changing C++ or Cython
code, rerun the editable install command to rebuild the native extensions.
