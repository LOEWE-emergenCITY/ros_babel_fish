^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros_babel_fish
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.26.110 (2026-11-30)
---------------------
* Synced AnyServiceCallback with rclcpp.
  - Added const reference service callback signatures (`ros2/rclcpp#3269 <https://github.com/ros2/rclcpp/issues/3269>`_).
  - Fixed leak of the tracing symbol string.
  - Fixed static_assert for invalid callback types that never triggered.
* Removed topic statistics support, rclcpp removed the API (`ros2/rclcpp#3203 <https://github.com/ros2/rclcpp/issues/3203>`_).
* Fixed invalid status messages dropping handling of correct status messages. (`#38 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/38>`_)
* Contributors: Stefan Fabian

5.26.90 (2026-09-18)
--------------------
* Decouple from Node using NodeInterfaces. Aligned APIs with rclcpp changes.
* Allow deferred service replies. (`#29 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/29>`_)
* Improve test flakiness with fast dds.
* Keep message libraries loaded in process so zenoh doesn't crash on process exit as it keeps dangling references to the type support.
* Added stats tool to measure message frequency, bandwidth, deserialization time and compression gains  (`#25 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/25>`_)
  * Added stats tool.
  * Ask overwrite if out file already exists.
  * Fixed bandwidth units.
  * Add compression support.
* Added rosidl::Buffer support.
* Contributors: Stefan Fabian

4.26.43 (2026-04-23)
--------------------
* C++20 compatibility.
* Contributors: Stefan Fabian

4.26.42 (2026-04-22)
--------------------
* ActionClient: Added enable_feedback_msg_optimization option to conform to new rolling interface.
* Contributors: Stefan Fabian

4.26.41 (2026-04-17)
--------------------
* Reduce array size to prevent compile errors on MSVC.
* Added conversion to YAML, JSON and an echo node as example. (`#16 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/16>`_)
  * Added conversion to YAML, JSON and an echo node as example.
* Add a deserialize method to Subscription (`#19 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/19>`_)
  * Add a deserialize method to Subscription to enable users to use a SerializedMessage and deserialize later.
  * Catch exceptions when deserializing.
* Contributors: Stefan Fabian

4.26.40 (2026-04-08)
--------------------
* Sync with rolling before Lyrical release. (`#18 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/18>`_)
  * Synced with rolling implementation of communication interfaces to preserve full compatibility and fix latest breaking change.
  * Updated CI, added pre-commit config and formatting.
  * Fix clang-format version used to 20.
  * Use testing sources in CI.
* Contributors: Stefan Fabian

3.26.30 (2026-03-09)
--------------------
* Updated rolling deprecated get_package_prefix.
* Fixed rolling deprecation warnings.
* Contributors: Stefan Fabian

3.25.111 (2025-11-30)
---------------------
* Wrap exceptions when creating service or action client with invalid topic as BabelFishException.
* Fixed ament package not found error not being caught and wrapped as TypeSupportException / BabelFishException.
* Added a get method for CompoundArrayMessage to obtain element as shared_ptr.
* Contributors: Stefan Fabian

3.25.11 (2025-11-11)
--------------------
* Added documentation and fixed tiny memory leak.
* Added convenience methods to message introspection wrapper.
* Fixed waiting indefinitely if topic is namespaced and added test case.
* Print warning when waiting for more than 3 seconds for topic.
* Updated CMake project version.
* Contributors: Stefan Fabian

3.25.2 (2025-02-07)
-------------------
* Refactored array size templating and improved compile time checks by moving checks to constexpr.
  Fixes (`#11 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/11>`_).
  This reduces the potential for errors and allows easier compile time checking.
  Many checks are also moved to constexpr and static assertions catching common errors at compile time instead of run time.
* Use no declaration instead of static assert for compilers that evaluate it even when not used.
* Added a method to get the actual underlying message from a compound message.
  Usage:
  using geometry_msgs::msg::Point;
  Point point = compound["position"].as<CompoundMessage>().message<Point>();
* Contributors: Stefan Fabian

0.10.2 (2024-12-03)
-------------------
* Fixes service server segfaulting (`#10 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/10>`_) and adds a new test to cover this.
* Added convenience methods to get and set values of compound messages.
* Updated export of cmake variables.
* Contributors: Stefan Fabian

0.10.1 (2024-10-25)
-------------------
* Add ActionServer (`#9 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/9>`_)
  * More verbose error message when trying to assign a value to a CompoundMessage.
  * Moved BabelFishAction definition to separate header in preparation for BabelFishActionServer.
  * Added BabelFishActionServer with tests.
  * Suppress false positive in cppcheck.
  * Enable inline suppression in cppcheck.
* Updated test message and added goal rejected and cancel rejected tests for client.
* Refactored action client and added new tests.
* Added more method documentation.
* Added convenience methods to create empty action goals with BabelFish.
* Improved exceptions in type support loading.
* Contributors: Stefan Fabian

0.9.5 (2024-10-11)
------------------
* Fixes to compile on Rolling. (`#8 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/8>`_)
  * Fixes to compile on Rolling.
  ROS 2 Rolling has made two changes that cause this package
  to not build in its current form:
  1. The TRACEPOINT macro has been renamed to TRACETOOLS_TRACEPOINT.
  2. The action_tutorials_interface package has been removed,
  since it was duplicating an action that was already available
  in example_interfaces.
  This commit fixes both of these issues.
  ---------
  Co-authored-by: Stefan Fabian <fabian@sim.tu-darmstadt.de>
* Contributors: Chris Lalancette

0.9.3 (2024-08-16)
------------------
* Updated dependencies.
  Removed test node. Examples serve the purpose.
* Contributors: Stefan Fabian

0.9.2 (2024-08-14)
------------------
* Initial release.
* Contributors: Stefan Fabian
