Telemetry update rate
=====================

This page documents how the periodic telemetry update works on Blackhole, what limits
how fast it can run, and how to characterize a higher rate on hardware. It is the
analysis and test plan for SYS-5795 ("Investigate increasing telemetry frequency").

.. note::

   Everything under "How it works today" and "What bounds the rate" comes from reading the
   source. The test plan has **not** been run yet.

How it works today
------------------

* ``StartTelemetryTimer()`` (``lib/tenstorrent/fw_common/telemetry.c``, ``SYS_INIT_APP``)
  starts a ``k_timer`` with period ``telem_update_interval``. The default is
  ``TELEM_UPDATE_INTERVAL_DEFAULT_MS`` (100 ms, ``telemetry.h``).
* The timer handler only calls ``k_work_submit()``. The work item runs on the **system work
  queue**, which also runs the 1 ms DVFS pass (``dvfs.c``), the fan controller
  (``fan_ctrl.c``), the message queue (``msgqueue.c``) and PCIe log flush. It is one thread
  with one FIFO.
* ``k_work_submit()`` on an already queued item is a no-op, so if a pass takes longer than
  the interval, ticks coalesce. The achieved period is then ``max(interval, pass time +
  queue wait)``. Nothing piles up.
* The kernel tick is 100 kHz (``CONFIG_SYS_CLOCK_TICKS_PER_SEC=100000``), so timer
  granularity is not a limit at 1 ms.

The interval is already a **runtime** setting, not a build-time one. The host sends the
characterization submessage ``TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL`` (``0x5``, payload
``interval_ms``). ``TelemetrySetUpdateInterval()`` restarts the timer immediately and
publishes the value in ``TAG_UPDATE_TELEM_SPEED``. ``0`` restores the default. The floor is
``TELEM_UPDATE_INTERVAL_MIN_MS`` = 1 ms and there is no upper bound. (The 19.15 release notes
still say 10-1000 ms; the code no longer enforces that.) The setting is not persistent: a
reset returns to 100 ms.

What runs per tick
~~~~~~~~~~~~~~~~~~

``telemetry_platform_update()`` in ``lib/tenstorrent/bh_arc/telemetry_bh.c``:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Source
     - Cost / behavior
   * - ``ReadTelemetryInternal(interval)``
     - Cached. Refreshes only if the cache is older than ``interval`` ms (``k_uptime_delta``,
       millisecond granularity). A refresh does one PVT sensor read, the AVS (SMBus/AVSBus)
       vcore voltage and current reads, GDDR west/east IO current, and ``get_gddr_temps()``,
       which reads one word from every enabled MRISC L1 over NOC. DVFS and fan control call
       the same function with a 1 ms staleness every pass, so the cache is already
       refreshed at up to 1 kHz whenever DVFS or fan control is enabled. Telemetry mostly
       just copies it.
   * - ``UpdateGddrTelemetry()``
     - Not cached. For every enabled GDDR instance, ``read_gddr_telemetry_table()`` reads the
       whole MRISC telemetry table over NOC (ARC DMA, timeout 500 ms, falls back to word
       reads). This is the largest per-tick NOC cost.
   * - ``UpdateEthTelemetry()``
     - Not cached. Per enabled ethernet tile: a TLB setup plus an L1 heartbeat read, and a
       TLB setup plus a PCS status read. Two NOC reads per tile.
   * - Clock reads
     - ``clock_control_get_rate`` for AICLK, AXICLK, ARCCLK and four L2CPUCLKs. PLL register
       reads, cheap.
   * - Fan, NOP counters, SMBus error count, input power
     - Memory reads. ``GetInputPower()`` returns a value the DMC pushed over SMBus, so it
       costs no bus traffic here.
   * - ``TAG_TIMER_HEARTBEAT``
     - Incremented once per pass. Useful to measure the achieved rate (see below).

Not part of this tick:

* The PCIe host log flush runs on its own 1 s timer (``tt_pcie_log.c``) and is not
  telemetry. It shares the system work queue.
* The host reads the table directly through the scratch RAM pointers (``SCRATCH_RAM[12/13]``)
  over PCIe/NOC and does not involve the ARC. The DMC reads over SMBus targets ``0x26/0x27``,
  which is served in SMBus target interrupt/handler context and reads the same array. So
  reader polling rate is independent of the update rate; it only sees fresher data.
* There is no lock around ``telemetry[]``. The ARC writes words in place (the GDDR block
  is accumulated locally, then stored), so a reader can see a mix of old and new values
  from one pass. Words are individually atomic. This is the same at 100 ms, but the window
  becomes proportionally more likely at 1 ms.

Shared resources a pass touches: the NOC2AXI TLB slots used by ``SetupEthTlb`` and
``SetupMriscL1Tlb``/``MriscL1Read32`` (shared with any other code that programs those TLBs, for
example memtest/GDDR messaging and the Ethernet code), the AVS/I2C master, the PVT sensor
RTIO context, and the ARC DMA engine.

What bounds the rate
--------------------

#. **System work queue contention.** This is the main limit. The DVFS timer runs at 1 ms
   (``DVFS_MSEC``) and its work item is ``k_work_submit``-ed from a timer ISR. A long
   telemetry pass in front of it delays DVFS or makes it skip ticks
   (``dvfs_dropped_ticks``). The header comment on ``TELEM_UPDATE_INTERVAL_MIN_MS`` says
   the same. Fan control and the message queue are delayed as well, so host message
   latency grows.
#. **Per-pass NOC cost.** Eight GDDR table DMA reads plus up to 28 ethernet tile reads (``MAX_ETH_INSTANCES`` = 14,
   two reads each), plus AVS reads when the cache is stale. Nobody has measured
   the pass duration. Plan below. If the pass is, say, 300 us, then at a 1 ms interval
   telemetry would own 30% of the system work queue.
#. **Staleness granularity.** ``ReadTelemetryInternal`` compares in whole milliseconds,
   so below 2 ms the sensor-backed fields are effectively refreshed at the DVFS rate
   rather than the telemetry rate, and an interval of 1 ms gives no more fresh sensor
   data than 2 ms does.
#. **Sensor physics.** PVT temperature has its own conversion time. The AVS vcore
   rail and the MRISC firmware (writes its telemetry table at its own cadence) set the
   real freshness of those values. Polling faster than the producer updates only adds
   duplicates. This is not measured yet.
#. **Value semantics that assume a window.** These change meaning with the rate:

   * ``TAG_ETH_LIVE_STATUS`` heartbeat bits mean "the ethernet heartbeat counter changed
     since the previous pass" (``GetEthHeartbeatStatus``). If the ethernet firmware
     increments its heartbeat slower than the telemetry pass, healthy tiles will report
     **not alive** on most passes. **This is the likeliest functional regression** from a
     faster rate.
   * ``TAG_NOP_ON_DURATION`` is the NOP-on time accumulated since the previous pass
     (a delta, not a running total), so a host that sums samples must know the interval, and
     a host that samples slower than the update rate loses time.
   * ``TAG_TIMER_HEARTBEAT`` counts passes. Consumers that assume 10 per second
     (watchdog-style "has it moved in N ms" checks) are only more conservative when faster.
   * ``TAG_UPDATE_TELEM_SPEED`` reports the interval; readers that use it as a sampling
     period get a smaller number.

Exposure to unresponsive tiles
------------------------------

The only guard on the per-tick NOC reads is the tile-enable bitmask
(``tile_enable.eth_enabled`` in ``eth.c``, ``dram_mask`` in ``telemetry_bh.c``). There is
no liveness check and no timeout on the ethernet L1 reads or the ``MriscL1Read32`` fallback.
The GDDR DMA burst has a 500 ms timeout, but on failure it falls through to those unbounded
word reads. A tile that is masked in but does not answer stalls the ARC with no bus timeout,
and only the watchdog recovers it.

Raising the rate multiplies how many such reads happen per second (10x at 10 ms, 100x at
1 ms), so it raises the chance of hitting a slow or hung MRISC or ethernet tile, and it
shrinks the margin for a slow MRISC response, since the next pass starts sooner. Do the
characterization on a healthy card with all GDDR and links trained, and do not run it
while a GDDR BIST or training failure is being debugged.

Host-memory reads through the PCIe tile are on a separate 1 s timer and are not affected by
this interval. Never read a clock-gated Tensix tile's L1 from the test harness: read ARC
status first as a control (must be ``0xc0de....``), and read NIU config rather than L1.

What has to change to raise the rate
------------------------------------

For rates down to 1 ms **no firmware change is required to start testing**: send
``TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL`` with the interval. A Kconfig for the default is
not needed for characterization, and adding one would only change what happens at boot.
No code change is made in this branch.

If characterization shows the pass is too expensive to run every millisecond, the options in
order of preference are:

#. **Per-field cadence.** Keep the 100 ms pass for the GDDR table and ethernet reads
   and refresh only the cached sensor fields (``ReadTelemetryInternal`` fields, fan, clocks,
   power, ``TIMER_HEARTBEAT``) at the fast rate. This keeps the NOC-heavy part out of the
   fast path and leaves the ethernet heartbeat semantics intact. It is a code change in
   ``telemetry_bh.c`` and needs a new split of ``telemetry_platform_update()``.
#. **Own the cost.** Move the telemetry work to a dedicated work queue at lower priority
   than DVFS, so a long pass cannot delay the DVFS tick. Adds a thread and a stack.
#. **Fix ethernet heartbeat semantics** (compare against a time window, or keep the 100 ms
   cadence for that one field) before shipping any rate that is faster than the ethernet
   heartbeat period.
#. **Observability.** Add a per-pass duration and max-period counter like the
   DVFS one (``dvfs_max_pass_us``, ``dvfs_max_period_us``) for telemetry, exposed through the
   existing counter message. Without it, the pass cost can only be inferred from the host.
   Small and default-preserving; do it first if the numbers below are too coarse.

Other things that **do not** limit the rate: the host read path (``tt-kmd``, ``luwen``,
``tt-smi`` read the ARC memory over PCIe without ARC involvement, and are bounded by their
own host overhead), and the DMC SMBus path (it reads the cached array).

Risks
-----

* DVFS jitter or skipped ticks, so slower throttling response. This is the safety-relevant
  one.
* Fan control and host message latency (``msgqueue`` runs on the same queue).
* Higher exposure to a hung tile (see above).
* Contention on the shared TLB slots and the NOC with other ARC users. A wedged NOC read
  stalls the ARC with no bus timeout and only the watchdog recovers it, so never run this
  with a tile in a bad state.
* False "ethernet down" reports (above).
* Thermal or power change from the extra ARC and NOC activity. Small, but check.
* The setting is volatile, so a reset restores 100 ms. That is also the rollback.

Test plan (pcb3, p300a)
-----------------------

Preparation. Run every hardware command under ``flock /tmp/sysfw-hw.lock``. Flashing
overwrites the card.

.. code-block:: shell

   source $WS/.venv/bin/activate
   export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
   cd $WS/tt-system-firmware
   west build --sysbuild -p -b tt_blackhole@p300a/tt_blackhole/smc app/smc
   flock /tmp/sysfw-hw.lock west flash -r tt_flash --force
   flock /tmp/sysfw-hw.lock sudo -E env PATH="$PATH" python3 scripts/smc_test_recovery.py --asic-id 0
   flock /tmp/sysfw-hw.lock sudo -E bash scripts/rescan-pcie.sh
   python3 scripts/check_card.py --verbose

Do a baseline with the unmodified build at the default 100 ms first. For a debug build that
adds the telemetry pass counters, use the pass-counter commit from item 4 above.

Method. For each interval in **100, 50, 20, 10, 5, 2, 1 ms**, in that order, ascending
risk:

#. Send ``TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL`` and read back ``TAG_UPDATE_TELEM_SPEED``.
#. Reset the DVFS counters (``COUNTER_CMD_CLEAR`` on the DVFS counter bank, see ``dvfs_counter_handler``).
#. Hold the load for 60 s while a host thread reads ``TAG_TIMER_HEARTBEAT`` as fast as it
   can, with timestamps (CLOCK_MONOTONIC_RAW, a pinned core). Run the sweep twice: idle, and
   under a Tensix load that exercises DVFS (the smoke stress test is a start; use
   ``e2e_stress.py``).
#. Read the DVFS counters (``dvfs_dropped_ticks``, ``dvfs_max_period_us``,
   ``dvfs_max_pass_us``) and, if the debug counters exist, the telemetry pass counters.
#. Record fields that can move on the faster tick: ``TAG_ETH_LIVE_STATUS``,
   ``TAG_GDDR_STATUS``, ``TAG_SMBUS_ERRORS``, ASIC and GDDR temperature, VCORE, power, DMC
   heartbeat/auto-reset.

Galaxy revC alternative
~~~~~~~~~~~~~~~~~~~~~~~

The same plan can target a shared Galaxy revC box instead of the p300a on pcb3. Build with
``west build --sysbuild -p -b tt_blackhole@galaxy_revc/tt_blackhole/smc app/smc``. What differs:

* There are 32 chips, each with its own SMC and telemetry table. Run the sweep on one chip
  first, and report the per-chip spread before touching more. Exposure to a hung tile is
  per chip, so one bad chip can wedge its own ARC and drop off the bus.
* The box is shared. Check that nobody else is using the chips before any run, and keep
  ``/dev/tenstorrent`` untouched until then.
* Do not flash, reset or send the interval message without Phillip's explicit OK for that
  box. The interval setting is volatile, but a wedged ARC still needs a reset to recover.
* The board layout, ethernet link count and GDDR population differ from p300a, so the
  ethernet heartbeat and DVFS numbers are not comparable between the two. Baseline each
  target separately.

The sweep helper
~~~~~~~~~~~~~~~~

``scripts/telemetry_rate_sweep.py`` automates the method above for one chip. By default it
is read-only: it polls ``TAG_TIMER_HEARTBEAT`` at the current interval and reports the
achieved period, the host read cost (the resolution limit), how often a few other tags
changed, and the DVFS counters (GET only). With ``--apply --intervals 100 20 5 1`` it sends
the interval message, clears the DVFS counters before each step and always restores the
default at the end. It reads ARC status as a control first and after every step, never
reads tile L1, and stops if the control fails. Because it does not flash or reset, the
override survives for the whole sweep; any SMC reset restores 100 ms. For a tt-metal run,
start the workload first and run the helper alongside it.

What to measure
~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1
   :widths: 28 36 36

   * - Metric
     - How
     - Pass
   * - Achieved period
     - Delta of ``TAG_TIMER_HEARTBEAT`` over wall clock; also per-sample timestamps of the
       moments it changes, giving a distribution (host jitter limits the resolution: report
       the host poll cost as the error bar).
     - Mean within 5% of requested; p99 within 2x of requested; no run of missed passes at
       intervals >= 5 ms.
   * - DVFS health
     - ``dvfs_dropped_ticks``, ``dvfs_max_period_us``, ``dvfs_max_pass_us`` over the run
     - Dropped ticks no greater than the 100 ms baseline; max period no more than 2 ms
       (2x the 1 ms tick) at the interval under test
   * - ARC load
     - Pass duration (debug counters) divided by interval. Without the counters, use the
       ``dvfs_max_pass_us`` and the heartbeat rate as indirect evidence.
     - Telemetry duty below 25% at the chosen interval
   * - Staleness / counters
     - Whether ``TAG_VCORE``, ``TAG_ASIC_TEMPERATURE`` and the GDDR temperature words change
       between consecutive heartbeats; ``TAG_NOP_ON_DURATION`` sum versus the expected
       NOP-on time
     - Informational: gives the useful rate for each field. Report the interval beyond which
       new passes produce no new data.
   * - Functional regressions
     - ``TAG_ETH_LIVE_STATUS`` heartbeat bits at each interval, with all links up and idle
     - Heartbeat bits stay set for all enabled tiles at the interval. If not, the rate is
       not shippable until the ethernet semantics are fixed
   * - Message latency
     - Round trip of a trivial message (for example a ping or a telemetry-tag read message)
       during the run
     - p99 no more than 2x baseline
   * - fw_bundle / boot behavior
     - After the sweep: ``smc_test_recovery.py`` reset, confirm ``TAG_UPDATE_TELEM_SPEED``
       returns to 100, ``TAG_FW_BUNDLE_VERSION`` unchanged, ``e2e_smoke.py`` passes
     - Smoke passes, interval back to 100 after reset
   * - Thermal and DMC
     - ASIC temp, VREG/board temp, fan speed, input power at 100 vs 1 ms under the same
       load; DMC log for auto-reset or heartbeat warnings
     - Within the noise of the baseline (< 1 C and < 1 W); no DMC warnings

Stop immediately and roll back if: ``dump_smc_state.py`` shows a non-zero crash reason or
hang PC, ARC status stops reading ``0xc0de....``, the card drops off PCIe, ``dvfs_dropped_ticks``
grows steadily, or any flash step fails. Do not record a result for a failed step.

Rollback
~~~~~~~~

#. Send the submessage with ``interval_ms = 0`` (restores 100 ms) -- or reset the SMC; the
   setting is not persistent.
#. If the card is unresponsive: ``smc_test_recovery.py --asic-id 0``, then
   ``scripts/rescan-pcie.sh``.
#. If a test image was flashed, reflash the production bundle with ``west flash -r tt_flash
   --force`` (or ``tt_bootstrap`` with ``update.fwbundle`` if the card has no working
   firmware) before leaving the card.

Open questions
--------------

* "Margins" in the SYS-5792 note: the Jira title says frequency, which is what is
  analyzed here. If "margins" means headroom (for example telemetry-based thermal or power
  margins), the same measurements apply but the pass criteria differ.
* How fast does the ethernet firmware increment its heartbeat? This sets the lower bound on
  the interval for correct ``TAG_ETH_LIVE_STATUS``.
* How often does the MRISC firmware update its telemetry table? This sets the useful rate
  for the GDDR fields.
