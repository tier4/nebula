^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package nebula_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.6.0 (2026-12-17)
------------------
* fix: link message packages through their exported target lists (`#606 <https://github.com/tier4/nebula/issues/606>`_)
  The aggregate ``<pkg>::<pkg>`` target of a message package only exists in recent rosidl_cmake
  releases, so Nebula did not configure on Humble installations that predate them.
* fix: replace ament_target_dependencies with target_link_libraries (`#585 <https://github.com/tier4/nebula/issues/585>`_)
  ROS 2 Lyrical removed ``ament_target_dependencies``, so Nebula did not configure there.
* feat(nebula_py): optionally keep the points that the downsample mask drops (`#566 <https://github.com/tier4/nebula/issues/566>`_)
  With ``filters_as_mask=True``, ``HesaiDecoder`` also outputs the points that the downsample mask
  drops, and each result's ``keep_mask`` flags the points that the mask keeps.
  ``make_downsample_mask_filter()`` builds the filter of a sensor model that is only known at
  runtime.
* feat(nebula_py): decode serialized messages (`#565 <https://github.com/tier4/nebula/issues/565>`_)
  ``decode()`` also takes a message as rosbags store it, together with its type. The C++ decoder
  deserializes it, which avoids a round trip through Python message objects.
* feat(nebula_py): add Python bindings for decoding Hesai packets without a ROS 2 node (`#548 <https://github.com/tier4/nebula/issues/548>`_)
  ``HesaiDecoder`` takes the parameters of the ROS 2 node as a dict, decodes ``PandarScan``,
  ``NebulaPackets`` and ``NebulaPacket`` messages and returns the completed scans as ``PointCloud2``
  messages with the number of packets lost. glog is now linked only into the generated node
  executables.
* Contributors: Max Schmeller
