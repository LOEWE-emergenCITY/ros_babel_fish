^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros_babel_fish
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.26.110 (2026-11-30)
---------------------
* Fixed invalid status messages dropping handling of correct status messages. (`#38 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/38>`_) (`#40 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/40>`_)
* Allow deferred service replies. (`#29 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/29>`_)
* [Backport jazzy] Added stats tool to measure message frequency, bandwidth, deserialization time and compression gains (`#27 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/27>`_)
  * Added stats tool.
  * Add compression support.
* Contributors: Stefan Fabian

2.26.40 (2026-04-17)
--------------------
* [Backport jazzy] Added conversion to YAML, JSON and an echo node as example. (`#17 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/17>`_)
  * Changes from `#16 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/16>`_.
  * Changes for jazzy compatibility.
* Add a deserialize method to Subscription (`#19 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/19>`_)
  * Add a deserialize method to Subscription to enable users to use a SerializedMessage and deserialize later.
  * Catch exceptions when deserializing.
* Fix MSVC build error: std::array size exceeds 32-bit limit (`#14 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/14>`_)
  * Fix MSVC build error: reduce std::array placeholder size to comply with 32-bit limit
* Contributors: Stefan Fabian

2.25.111 (2025-11-30)
---------------------
* Wrap exceptions when creating service or action client with invalid topic as BabelFishException.
* Fixed ament package not found error not being caught and wrapped as TypeSupportException / BabelFishException.
* Added a get method for CompoundArrayMessage to obtain element as shared_ptr.
* Contributors: Stefan Fabian

2.25.11 (2025-11-11)
--------------------
* Added documentation and fixed tiny memory leak.
* Added convenience methods to message introspection wrapper.
* Fixed waiting indefinitely if topic is namespaced and added test case.
* Print warning when waiting for more than 3 seconds for topic.
* Updated CMake project version.
* Contributors: Stefan Fabian

2.25.2 (2025-02-07)
-------------------
* Fixed FixedLengthArray assigns in CompoundMessages (`#11 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/11>`_).
* Use no declaration instead of static assert for compilers that evaluate it even when not used.
* Added a method to get the actual underlying message from a compound message.
  Usage:
  using geometry_msgs::msg::Point;
  Point point = compound["position"].as<CompoundMessage>().message<Point>();
* Replaced action_tutorials_interfaces by example_interfaces.
* Contributors: Stefan Fabian

0.10.3 (2024-12-03)
-------------------
* Fixes service server segfaulting (`#10 <https://github.com/LOEWE-emergenCITY/ros_babel_fish/issues/10>`_) and adds a new test to cover this.
* Added convenience methods to get and set values of compound messages.
* Updated export of cmake variables.
* Contributors: Stefan Fabian

0.10.0 (2024-10-25)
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

0.9.3 (2024-08-16)
------------------
* Updated dependencies.
  Removed test node. Examples serve the purpose.
* Contributors: Stefan Fabian

0.9.2 (2024-08-14)
------------------
* Initial release.
* Contributors: Stefan Fabian
