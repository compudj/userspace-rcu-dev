# SPDX-FileCopyrightText: 2023 EfficiOS Inc.
#
# SPDX-License-Identifier: MIT

AM_CPPFLAGS += -I$(top_srcdir)/src -I$(top_srcdir)/tests/utils -I$(top_srcdir)/tests/common

LOG_DRIVER_FLAGS = --merge --comments
LOG_DRIVER = env AM_TAP_AWK='$(AWK)' \
	URCU_TESTS_SRCDIR='$(abs_top_srcdir)/tests' \
	URCU_TESTS_BUILDDIR='$(abs_top_builddir)/tests' \
	$(SHELL) $(top_srcdir)/tests/utils/tap-driver.sh

noinst_PROGRAMS = \
	get_cpu_mask_from_sysfs \
	get_cpu_mask_from_sysfs_cxx \
	get_max_cpuid_from_sysfs \
	get_max_cpuid_from_sysfs_cxx \
	test_arch \
	test_arch_cxx \
	test_get_max_cpuid_from_mask \
	test_get_max_cpuid_from_mask_cxx \
	test_get_possible_cpus_array_len \
	test_get_possible_cpus_array_len_cxx \
	test_uatomic \
	test_uatomic_cxx \
	test_urcu_ft_unit \
	test_urcu_ft_unit_cxx \
	test_urcu_ft_memb \
	test_urcu_ft_mb \
	test_rcu_txn_sw \
	test_rcu_txn_cache \
	test_rcu_mcas \
	test_rcu_txn \
	test_rcu_txn_grow \
	test_rcu_txn_fallback \
	test_rcu_txn_validate \
	test_rcu_txn_settle_premise \
	test_rcu_txn_reserve_overflow \
	test_rcu_txn_sw_list \
	test_rcu_txn_sw_list_concurrent \
	test_rcu_txn_list \
	test_rcu_txn_list_guarded \
	test_rcu_txn_list_compose \
	test_rcu_txn_list_replace \
	test_fair_mutex \
	test_urcu_poll \
	test_urcu_multiflavor \
	test_urcu_multiflavor_cxx \
	test_urcu_multiflavor_dynlink \
	test_urcu_multiflavor_dynlink_cxx \
	test_urcu_multiflavor_single_unit \
	test_urcu_multiflavor_single_unit_cxx \
	test_urcu_multiflavor_single_unit_dynlink \
	test_urcu_multiflavor_single_unit_dynlink_cxx \
	test_build \
	test_build_cxx \
	test_build_dynlink \
	test_build_dynlink_cxx \
	test_build_strict_c99 \
	test_build_strict_c11

dist_noinst_SCRIPTS = \
	test_get_cpu_mask_from_sysfs \
	test_get_cpu_mask_from_sysfs_cxx \
	test_get_max_cpuid_from_sysfs \
	test_get_max_cpuid_from_sysfs_cxx

TESTS = \
	test_arch \
	test_arch_cxx \
	test_get_cpu_mask_from_sysfs \
	test_get_cpu_mask_from_sysfs_cxx \
	test_get_max_cpuid_from_mask \
	test_get_max_cpuid_from_mask_cxx \
	test_get_max_cpuid_from_sysfs \
	test_get_max_cpuid_from_sysfs_cxx \
	test_get_possible_cpus_array_len \
	test_get_possible_cpus_array_len_cxx \
	test_uatomic \
	test_uatomic_cxx \
	test_urcu_ft_unit \
	test_urcu_ft_unit_cxx \
	test_urcu_ft_memb \
	test_urcu_ft_mb \
	test_rcu_txn_sw \
	test_rcu_txn_cache \
	test_rcu_mcas \
	test_rcu_txn \
	test_rcu_txn_grow \
	test_rcu_txn_fallback \
	test_rcu_txn_validate \
	test_rcu_txn_settle_premise \
	test_rcu_txn_reserve_overflow \
	test_rcu_txn_sw_list \
	test_rcu_txn_sw_list_concurrent \
	test_rcu_txn_list \
	test_rcu_txn_list_guarded \
	test_rcu_txn_list_compose \
	test_rcu_txn_list_replace \
	test_fair_mutex \
	test_urcu_poll \
	test_urcu_multiflavor \
	test_urcu_multiflavor_cxx \
	test_urcu_multiflavor_dynlink \
	test_urcu_multiflavor_dynlink_cxx \
	test_urcu_multiflavor_single_unit \
	test_urcu_multiflavor_single_unit_cxx \
	test_urcu_multiflavor_single_unit_dynlink \
	test_urcu_multiflavor_single_unit_dynlink_cxx \
	test_build \
	test_build_cxx \
	test_build_dynlink \
	test_build_dynlink_cxx \
	test_build_strict_c99 \
	test_build_strict_c11

noinst_HEADERS = test_urcu_multiflavor.h

URCU_COMMON_LIB=$(top_builddir)/src/liburcu-common.la
URCU_LIB=$(top_builddir)/src/liburcu.la
URCU_QSBR_LIB=$(top_builddir)/src/liburcu-qsbr.la
URCU_MB_LIB=$(top_builddir)/src/liburcu-mb.la
URCU_BP_LIB=$(top_builddir)/src/liburcu-bp.la
URCU_CDS_LIB=$(top_builddir)/src/liburcu-cds.la
TAP_LIB=$(top_builddir)/tests/utils/libtap.a

get_cpu_mask_from_sysfs_cxx_SOURCES = get_cpu_mask_from_sysfs_cxx.cpp
get_cpu_mask_from_sysfs_SOURCES = get_cpu_mask_from_sysfs.c
get_max_cpuid_from_sysfs_cxx_SOURCES = get_max_cpuid_from_sysfs_cxx.cpp
get_max_cpuid_from_sysfs_SOURCES = get_max_cpuid_from_sysfs.c

test_arch_SOURCES = test_arch.c
test_arch_LDADD = $(URCU_COMMON_LIB) $(TAP_LIB)

test_arch_cxx_SOURCES = test_arch_cxx.cpp
test_arch_cxx_LDADD = $(URCU_COMMO_LIB) $(TAP_LIB)

test_get_max_cpuid_from_mask_SOURCES = test_get_max_cpuid_from_mask.c
test_get_max_cpuid_from_mask_LDADD = $(TAP_LIB)

test_get_max_cpuid_from_mask_cxx_SOURCES = test_get_max_cpuid_from_mask_cxx.cpp
test_get_max_cpuid_from_mask_cxx_LDADD = $(TAP_LIB)

test_get_possible_cpus_array_len_SOURCES = test_get_possible_cpus_array_len.c
test_get_possible_cpus_array_len_LDADD = $(TAP_LIB)

test_get_possible_cpus_array_len_cxx_SOURCES = test_get_possible_cpus_array_len_cxx.cpp
test_get_possible_cpus_array_len_cxx_LDADD = $(TAP_LIB)

test_uatomic_SOURCES = test_uatomic.c
test_uatomic_LDADD = $(URCU_COMMON_LIB) $(TAP_LIB)

test_uatomic_cxx_SOURCES = test_uatomic_cxx.cpp
test_uatomic_cxx_LDADD = $(URCU_COMMON_LIB) $(TAP_LIB)

test_urcu_ft_unit_SOURCES = test_urcu_ft_unit.c
test_urcu_ft_unit_CFLAGS = -DRCU_QSBR $(AM_CFLAGS)
test_urcu_ft_unit_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_urcu_ft_unit_cxx_SOURCES = test_urcu_ft_unit_cxx.cpp
test_urcu_ft_unit_cxx_CFLAGS = -DRCU_QSBR $(AM_CFLAGS)
test_urcu_ft_unit_cxx_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_urcu_ft_memb_SOURCES = test_urcu_ft_memb.c
test_urcu_ft_memb_CFLAGS = -DRCU_MEMB $(AM_CFLAGS)
test_urcu_ft_memb_LDADD = $(URCU_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

# The same source on the mb flavor: the grace-period progress tests.
test_urcu_ft_mb_SOURCES = test_urcu_ft_memb.c
test_urcu_ft_mb_CFLAGS = -DRCU_MB $(AM_CFLAGS)
test_urcu_ft_mb_LDADD = $(URCU_MB_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_rcu_txn_sw_SOURCES = test_rcu_txn_sw.c
test_rcu_txn_sw_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_mcas_SOURCES = test_rcu_mcas.c
test_rcu_mcas_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_SOURCES = test_rcu_txn.c
test_rcu_txn_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_settle_premise_SOURCES = test_rcu_txn_settle_premise.c
test_rcu_txn_settle_premise_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_reserve_overflow_SOURCES = test_rcu_txn_reserve_overflow.c
test_rcu_txn_reserve_overflow_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_grow_SOURCES = test_rcu_txn_grow.c
test_rcu_txn_grow_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_fallback_SOURCES = test_rcu_txn_fallback.c
test_rcu_txn_fallback_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_validate_SOURCES = test_rcu_txn_validate.c
test_rcu_txn_validate_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)




test_rcu_txn_sw_list_SOURCES = test_rcu_txn_sw_list.c
test_rcu_txn_sw_list_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_sw_list_concurrent_SOURCES = test_rcu_txn_sw_list_concurrent.c
test_rcu_txn_sw_list_concurrent_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_list_SOURCES = test_rcu_txn_list.c
test_rcu_txn_list_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_list_guarded_SOURCES = test_rcu_txn_list_guarded.c
test_rcu_txn_list_guarded_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_list_compose_SOURCES = test_rcu_txn_list_compose.c
test_rcu_txn_list_compose_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_list_replace_SOURCES = test_rcu_txn_list_replace.c
test_rcu_txn_list_replace_LDADD = $(URCU_QSBR_LIB) $(URCU_COMMON_LIB) $(TAP_LIB)

test_rcu_txn_cache_SOURCES = test_rcu_txn_cache.c
test_rcu_txn_cache_LDADD = $(URCU_COMMON_LIB) $(TAP_LIB) -lpthread

test_fair_mutex_SOURCES = test_fair_mutex.c
test_fair_mutex_LDADD = $(URCU_COMMON_LIB) $(TAP_LIB)

test_urcu_poll_SOURCES = test_urcu_poll.c
test_urcu_poll_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(URCU_COMMON_LIB) $(TAP_LIB) \
	$(DL_LIBS)

test_urcu_multiflavor_SOURCES = test_urcu_multiflavor.c \
	test_urcu_multiflavor-memb.c \
	test_urcu_multiflavor-mb.c \
	test_urcu_multiflavor-qsbr.c \
	test_urcu_multiflavor-bp.c
test_urcu_multiflavor_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_cxx_SOURCES = test_urcu_multiflavor_cxx.cpp \
	test_urcu_multiflavor-memb_cxx.cpp \
	test_urcu_multiflavor-mb_cxx.cpp \
	test_urcu_multiflavor-qsbr_cxx.cpp \
	test_urcu_multiflavor-bp_cxx.cpp
test_urcu_multiflavor_cxx_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_dynlink_SOURCES = test_urcu_multiflavor.c \
	test_urcu_multiflavor-memb.c \
	test_urcu_multiflavor-mb.c \
	test_urcu_multiflavor-qsbr.c \
	test_urcu_multiflavor-bp.c
test_urcu_multiflavor_dynlink_CFLAGS = -DDYNAMIC_LINK_TEST $(AM_CFLAGS)
test_urcu_multiflavor_dynlink_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_dynlink_cxx_SOURCES = test_urcu_multiflavor_cxx.cpp \
	test_urcu_multiflavor-memb_cxx.cpp \
	test_urcu_multiflavor-mb_cxx.cpp \
	test_urcu_multiflavor-qsbr_cxx.cpp \
	test_urcu_multiflavor-bp_cxx.cpp
test_urcu_multiflavor_dynlink_cxx_CXXFLAGS = -DDYNAMIC_LINK_TEST $(AM_CXXFLAGS)
test_urcu_multiflavor_dynlink_cxx_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_single_unit_SOURCES = test_urcu_multiflavor_single_unit.c
test_urcu_multiflavor_single_unit_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_single_unit_cxx_SOURCES = test_urcu_multiflavor_single_unit_cxx.cpp
test_urcu_multiflavor_single_unit_cxx_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_single_unit_dynlink_SOURCES = test_urcu_multiflavor_single_unit.c
test_urcu_multiflavor_single_unit_dynlink_CFLAGS = -DDYNAMIC_LINK_TEST $(AM_CFLAGS)
test_urcu_multiflavor_single_unit_dynlink_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_urcu_multiflavor_single_unit_dynlink_cxx_SOURCES = test_urcu_multiflavor_single_unit_cxx.cpp
test_urcu_multiflavor_single_unit_dynlink_cxx_CXXFLAGS = -DDYNAMIC_LINK_TEST $(AM_CXXFLAGS)
test_urcu_multiflavor_single_unit_dynlink_cxx_LDADD = $(URCU_LIB) $(URCU_MB_LIB) \
	$(URCU_QSBR_LIB) $(URCU_BP_LIB) $(TAP_LIB)

test_build_SOURCES = \
	test_build.c
test_build_LDADD = $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_build_cxx_SOURCES = \
	test_build_cxx.cpp
test_build_cxx_LDADD = $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_build_dynlink_SOURCES = \
	test_build.c
test_build_dynlink_CFLAGS = -DDYNAMIC_LINK_TEST $(AM_CFLAGS)
test_build_dynlink_LDADD = $(URCU_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_build_dynlink_cxx_SOURCES = \
	test_build_cxx.cpp
test_build_dynlink_cxx_CXXFLAGS = -DDYNAMIC_LINK_TEST $(AM_CXXFLAGS)
test_build_dynlink_cxx_LDADD = $(URCU_LIB) $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

# The inline headers in strict ISO C mode.  Do not use AM_CPPFLAGS: it
# forces config.h in, and the feature-test macros of config.h would hide
# a header which needs one.  Do not use AM_CFLAGS either: its -pthread
# defines _REENTRANT, which glibc takes as _POSIX_C_SOURCE=199506L.
TEST_BUILD_STRICT_CPPFLAGS = -I$(top_builddir)/include -I$(top_srcdir)/include \
	-I$(top_srcdir)/tests/utils
TEST_BUILD_STRICT_CFLAGS = -Wall -Wextra -Werror=implicit-function-declaration
TEST_BUILD_STRICT_LDADD = $(URCU_COMMON_LIB) $(URCU_CDS_LIB) $(TAP_LIB)

test_build_strict_c99_SOURCES = test_build_strict.c
test_build_strict_c99_CPPFLAGS = $(TEST_BUILD_STRICT_CPPFLAGS)
test_build_strict_c99_CFLAGS = -std=c99 $(TEST_BUILD_STRICT_CFLAGS)
test_build_strict_c99_LDADD = $(TEST_BUILD_STRICT_LDADD)

test_build_strict_c11_SOURCES = test_build_strict.c
test_build_strict_c11_CPPFLAGS = $(TEST_BUILD_STRICT_CPPFLAGS)
test_build_strict_c11_CFLAGS = -std=c11 $(TEST_BUILD_STRICT_CFLAGS)
test_build_strict_c11_LDADD = $(TEST_BUILD_STRICT_LDADD)
