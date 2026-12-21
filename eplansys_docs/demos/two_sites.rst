The two-site survey
===================

:doc:`survey` with two independently contaminated sites, ``north`` and
``south``. The scouts ``north`` and ``south`` each carry the only instrument
that reads their own site; ``relay`` must learn both findings and ``observer``
must learn neither. The goal has six conjuncts, the survey's three per site.

The two halves of the policy share no atoms, agents or locations, and no action
of one occurs in a precondition of the other. Dispatched one node at a time,
the policy takes the sum of both halves' durations; with overlap the halves run
together.

The EPDDL sources are grounded by ``plank`` at start-up.

Usage
-----

.. code-block:: bash

   ros2 launch eplansys_demo survey_sites_launch.py
   ros2 launch eplansys_demo survey_sites_launch.py north:=clean south:=dirty
   ros2 launch eplansys_demo survey_sites_launch.py parallel:=true

``north`` and ``south`` set the reported state of each site; each of the four
combinations executes a different branch. ``parallel:=true`` sets the solver's
``overlap`` parameter; the policy's actions are the same in both modes.

Goal
----

.. code-block:: lisp

   (:goal
     (and
       ([Kw. north] (contaminated-north))
       ([Kw. relay] (contaminated-north))
       (<Kw. observer> (contaminated-north))
       ([Kw. south] (contaminated-south))
       ([Kw. relay] (contaminated-south))
       (<Kw. observer> (contaminated-south))))

Modelling notes
---------------

Instruments
   Without instruments the cheapest policy sends one robot to both sites,
   which leaves nothing to overlap. Declaring, as common knowledge, that only
   ``north`` can read the north site assigns the halves to different agents.

Fully specified instruments
   An instrument atom the initial theory leaves open is one the model is
   uncertain about: eight open instrument atoms designate 256 worlds where 4
   suffice. The problem therefore states every agent's instruments.

Overlap
-------

With ``overlap`` disabled (the default), nodes are dispatched one at a time and
the mission takes about 24 s: 18 s of declared duration plus dispatch overhead.

With it enabled, the solver schedules the policy it found, starting each action
as early as the commutation test allows, and returns a temporal policy
(:ref:`arch-temporal`). Two actions overlap only when their epistemic updates
commute in every state the running set can pass through. The planner logs the
result:

.. code-block:: text

   [epistemic] policy scheduled with overlap: 11 items, worst-case makespan 12.00 s

.. list-table:: Makespan of the two-site mission.
   :header-rows: 1
   :widths: 40 30 30

   * - Dispatch
     - Declared duration
     - Measured
   * - sequential
     - 18 s
     - ≈ 24 s
   * - overlapped
     - 12 s
     - ≈ 17 s

The measured times are means of four runs, one per combination of ``north`` and
``south``.

Each half has 9 s of declared duration. The schedule keeps the order in which
the untimed policy lists its actions and starts nothing that is selected by a
sensing action before that action ends, so it does not reach 9 s. Planning with
durations (``temporal``) does not have that restriction.
