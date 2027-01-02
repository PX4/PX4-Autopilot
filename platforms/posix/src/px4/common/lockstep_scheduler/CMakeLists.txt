cmake_minimum_required(VERSION 3.10)

# We want to test the lockstep schedule even if it is not used otherwise.
px4_add_library(lockstep_scheduler
	src/lockstep_scheduler.cpp
	src/lockstep_components.cpp
	src/lockstep_turns.cpp
)

target_include_directories(lockstep_scheduler
	PUBLIC
	${CMAKE_CURRENT_SOURCE_DIR}/include
)

px4_add_functional_gtest(SRC test/src/lockstep_scheduler_test.cpp LINKLIBS lockstep_scheduler)
px4_add_functional_gtest(SRC test/src/lockstep_components_test.cpp LINKLIBS lockstep_scheduler)
px4_add_functional_gtest(SRC test/src/lockstep_turns_test.cpp LINKLIBS lockstep_scheduler)

if(ENABLE_LOCKSTEP_SCHEDULER) # px4_sitl_test runs without lockstep, "make tests_vtest_moving" with it
	px4_add_functional_gtest(SRC test/src/lockstep_repeat_test.cpp LINKLIBS lockstep_scheduler)
endif()
