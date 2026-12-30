# SPDX-License-Identifier: GPL-2.0
#
# b67's AC-PHY (b67-next/phy_ac.c) against the BCM4366c0's own firmware, the
# efw-monitor-dbg captures of b43-next-traces bcm43664-rev4/askey-rtv1907
# (traces/efw-full, efw-sweep and efw-sweep-dfs20). The driver's files are
# compiled as they are, against the kernel headers, as ../integration does
# (KVER, K and KG as there); the bus under them is bus.c and user.c, which
# log the accesses and answer the reads from the capture.
#
#   make check     every segment of SEGMENTS, scored; fails under MIN
#   make gen       tables_phy_ac.[ch] and radio_20693.[ch]'s rows from the
#                  captures, through trace-tools' efw-sites (TRACE_TOOLS)
#   make gen24     tables_phy_ac_2g.[ch] from the 2.4 GHz capture (EFW24)
#   make b67-phy-ac

include ../paths.mk
include $(REPO)/b67-next/files.mk

KVER    ?= $(shell ls /usr/src/ | grep -oE '^linux-headers-[0-9.]+-[0-9]+$$' | head -1 | sed 's/linux-headers-//')
K       ?= /usr/src/linux-headers-$(KVER)
KG      ?= /usr/src/linux-headers-$(KVER)-generic
B       := build

KINC := -I$(REPO)/include -I$(KG)/include -I$(K)/include -I$(K)/include/uapi \
        -I$(KG)/include/generated/uapi \
        -I$(K)/arch/x86/include -I$(K)/arch/x86/include/uapi \
        -I$(KG)/arch/x86/include/generated \
        -I$(KG)/arch/x86/include/generated/uapi

KFLAGS := -nostdinc -I$(REPO)/b67-next -I$(REPO) $(KINC) -D__KERNEL__ -DMODULE \
          -DKBUILD_MODNAME=\"b43_next\" \
          -include $(K)/include/linux/kconfig.h \
          -include $(K)/include/linux/compiler_types.h \
          -O2 -fno-strict-aliasing -fno-common -std=gnu11 \
          -Wall -Werror -Wno-pointer-sign -Wno-address-of-packed-member \
          -Wno-unused-function -mno-red-zone -mgeneral-regs-only \
          -include $(REPO)/compat/compat.h

# The radar detector's arming on DFS chanspecs, as Kbuild's B43_NEXT_B67_DFS=y
B43_NEXT_B67_DFS ?= y
KFLAGS += $(if $(filter y,$(B43_NEXT_B67_DFS)),-DCONFIG_B43_NEXT_B67_DFS=1)

AUTOCONF := $(KG)/include/config/auto.conf
KFLAGS += $(shell sed -n 's/^CONFIG_CC_MS_EXTENSIONS=//p' $(AUTOCONF))
KFLAGS += $(if $(shell grep -s '^CONFIG_FUNCTION_TRACER=y' $(AUTOCONF)),-DCC_USING_FENTRY)
KFLAGS += $(if $(shell grep -sw 'define kzalloc_flex' $(K)/include/linux/slab.h),-DB43_NEXT_HAVE_KZALLOC_OBJ)

UFLAGS := -O2 -g -Wall -Werror -std=gnu11

DRIVER := phy_common.c phy_ac.c phy_ac_cal.c radio_20693.c tables_phy_ac.c \
	  tables_phy_ac_2g.c \
	  qmath.c fw.c lmac.c
OBJS := $(addprefix $(B)/,$(DRIVER:.c=.o)) $(B)/bus.o $(B)/kshim.o \
        $(B)/bcm47xx_sprom.o \
        $(B)/user.o

EFW := $(TRACES)/bcm43664-rev4/askey-rtv1907/traces
CAPTURE := efw-full/full

SWEEP := efw-sweep
DFS := efw-sweep-dfs20
APS := ap-01:ap:d028:d024:$(SWEEP)/01-ch40-bw20:311da:3e7fd \
       ap-02:ap:d02c:d028:$(SWEEP)/02-ch44-bw20:5d272:6a895 \
       ap-03:ap:d826:d02c:$(SWEEP)/03-ch36-bw40:85c63:93249 \
       ap-04:ap:d82e:d826:$(SWEEP)/04-ch44-bw40:b1459:bea3b \
       ap-05:ap:d897:d82e:$(SWEEP)/05-ch149-bw40:dd922:eaf04 \
       ap-06:ap:d89f:d897:$(SWEEP)/06-ch157-bw40:1048a2:111e84 \
       ap-07:ap:e02a:d89f:$(SWEEP)/07-ch36-bw80:137a28:14503f \
       ap-08:ap:e09b:e02a:$(SWEEP)/08-ch149-bw80:16ee5c:17c475 \
       ap-09:ap:e03a:e09b:$(SWEEP)/09-ch52-bw80:1a8df7:1b641f \
       ap-10:apr:e06a:e03a:$(SWEEP)/10-ch100-bw80:1fbf08:20952d \
       ap-11:apr:e08a:e06a:$(SWEEP)/11-ch132-bw80:2552bf:2628e4 \
       ap-12:apr:d024:e08a:$(SWEEP)/12-ch36-bw20:2b1fa1:2bf5d0 \
       ap-13:apr:d028:d024:$(SWEEP)/13-ch40-bw20:2da432:2e7a61 \
       ap-14:apr:d02c:d028:$(SWEEP)/14-ch44-bw20:3069aa:313fd9 \
       ap-15:apr:d030:d02c:$(SWEEP)/15-ch48-bw20:330809:33de3c \
       ap-16:apr:d090:d030:$(SWEEP)/16-ch144-bw20:35b09e:3686cf \
       ap-17:apr:d095:d090:$(SWEEP)/17-ch149-bw20:3794af:386ad4 \
       ap-dfs-01:apr:d038:d034:$(DFS)/01-ch56-bw20:56311:63944 \
       ap-dfs-02:apr:d03c:d038:$(DFS)/02-ch60-bw20:a3210:b0843

CALS := cal-36:cal:d024:d090:$(CAPTURE):de093:e8469 \
	cal-40:cal:d028:d028:$(SWEEP)/01-ch40-bw20:40106:4b22e \
	cal-44:cal:d02c:d02c:$(SWEEP)/02-ch44-bw20:6c19e:76b3e \
	cal-36-40:cal:d826:d826:$(SWEEP)/03-ch36-bw40:94b56:9f66e \
	cal-44-40:cal:d82e:d82e:$(SWEEP)/04-ch44-bw40:c0348:cad80 \
	cal-149-40:cal:d897:d897:$(SWEEP)/05-ch149-bw40:ec811:f6ca7 \
	cal-157-40:cal:d89f:d89f:$(SWEEP)/06-ch157-bw40:113791:11daa7 \
	cal-36-80:cal:e02a:e02a:$(SWEEP)/07-ch36-bw80:146951:159ce2 \
	cal-149-80:cal:e09b:e09b:$(SWEEP)/08-ch149-bw80:17dd84:18ffa1 \
	cal-52-80:cal:e03a:e03a:$(SWEEP)/09-ch52-bw80:1cc0ba:1e0e05 \
	cal-100-80:cal:e06a:e06a:$(SWEEP)/10-ch100-bw80:2234e5:23826e \
	cal-132-80:cal:e08a:e08a:$(SWEEP)/11-ch132-bw80:27911c:28d1bb \
	cal-36b:cal:d024:d024:$(SWEEP)/12-ch36-bw20:2c0ed7:2cb3cb \
	cal-40b:cal:d028:d028:$(SWEEP)/13-ch40-bw20:2e9366:2f4622 \
	cal-44b:cal:d02c:d02c:$(SWEEP)/14-ch44-bw20:3158dd:320279 \
	cal-48:cal:d030:d030:$(SWEEP)/15-ch48-bw20:33f73b:34a0ef \
	cal-149:cal:d095:d095:$(SWEEP)/17-ch149-bw20:3883db:3925d1 \
	cal-56:cal:d038:d038:$(DFS)/01-ch56-bw20:7a48b:873b3

# The MAC's up of efw-full, from the core's reset to the PHY's init,
# with rev 65's firmware files from B67_FW_DIR (b67-fwcutter.py); without
# them, not run
MACUPS := $(if $(B67_FW_DIR),macup-36:macup:d024:d024:$(CAPTURE):1739f:18425)

# The MAC's enable after the PHY's init
MACENS := macen-36:macen:d024:d024:$(CAPTURE):258ea:258f8

# The temperature's: the first after an up, one of the watchdog's
TEMPS := temp-36:temp:d024:d024:$(CAPTURE):dd7f7:ddfb4 \
	temp-40:temp:d028:d028:$(SWEEP)/01-ch40-bw20:3f85c:40019 \
	temp-100-80:temp:e06a:e06a:$(SWEEP)/10-ch100-bw80:2515a8:251d65 \
	temp-56:temp:d038:d038:$(DFS)/01-ch56-bw20:a0359:a0b16

# A segment: name, mode, chanspec, the one programmed before, capture, first
# and last seq. An ap is the init of an up as an AP (capture_efw_ap.sh), from
# its chanspec to the MAC's enable; the first up after the firmware's boot
# (00 of each sweep) is not one. An apr is one after an up on a DFS
# channel, with the radar detector armed. A cal is the calibration that follows an
# up or the way back of a scan, from the TX power control's reads to the
# MAC's enable, with the chanspec whose nominal TX gain it starts from: the
# up's own, the way back's chanspec before it.
SEGMENTS := up-36:init:d024:d024:$(CAPTURE):18426:258ed \
	    sw-40:switch:d028:d024:$(CAPTURE):26519:2cf06 \
	    sw-44:switch:d02c:d028:$(CAPTURE):2da75:34462 \
	    sw-48:switch:d030:d02c:$(CAPTURE):34fc2:3b9af \
	    sw-149:switch:d095:d030:$(CAPTURE):3c598:42f8b \
	    sw-153:switch:d099:d095:$(CAPTURE):43aeb:4a4d8 \
	    sw-157:switch:d09d:d099:$(CAPTURE):4b037:51a24 \
	    sw-161:switch:d0a1:d09d:$(CAPTURE):525f9:58fe6 \
	    sw-165:switch:d0a5:d0a1:$(CAPTURE):59b4b:60534 \
	    sw-52:switch:d034:d0a5:$(CAPTURE):6109a:67a87 \
	    sw-56:switch:d038:d034:$(CAPTURE):6861d:6f010 \
	    sw-60:switch:d03c:d038:$(CAPTURE):6fb33:76520 \
	    sw-64:switch:d040:d03c:$(CAPTURE):77042:7da2f \
	    sw-100:switch:d064:d040:$(CAPTURE):7e5c6:84fb3 \
	    sw-104:switch:d068:d064:$(CAPTURE):85adb:8c4c8 \
	    sw-108:switch:d06c:d068:$(CAPTURE):8cfeb:939de \
	    sw-112:switch:d070:d06c:$(CAPTURE):94576:9af63 \
	    sw-116:switch:d074:d070:$(CAPTURE):9ba86:a2473 \
	    sw-120:switch:d078:d074:$(CAPTURE):a2f9a:a9987 \
	    sw-124:switch:d07c:d078:$(CAPTURE):aa51e:b0f0b \
	    sw-128:switch:d080:d07c:$(CAPTURE):b1a2d:b841a \
	    sw-132:switch:d084:d080:$(CAPTURE):b8f3d:bf92a \
	    sw-136:switch:d088:d084:$(CAPTURE):c0c89:c7676 \
	    sw-140:switch:d08c:d088:$(CAPTURE):c8199:ceb86 \
	    sw-144:switch:d090:d08c:$(CAPTURE):cf6a8:d6095 \
	    ret-36:switch:d024:d090:$(CAPTURE):d6c38:dd62c \
	    $(APS) $(CALS) $(TEMPS) $(MACUPS) $(MACENS)

# Every capture a segment reads, decoded
OPS := $(sort $(foreach s,$(SEGMENTS),$(B)/$(word 5,$(subst :, ,$(s))).ops))

# 2.4 GHz: the ups as an AP of trace A, the AP-344's own firmware 10.28.2
# (ucode 1128.17924) on its 2.4 GHz radio, efw-monitor-dbg, of the file
# EFW24 names; without it, not run. Each is a chanspec, the one before, and
# the first and last seq, from the chanspec's write to the MAC's enable.
EFW24 ?=
UPS_24 := 1001:1001:265a3:32da0 1006:1001:b2601:bed5f 100b:1006:ebdee:f8556 \
	  1803:100b:12856d:134d22 1904:1803:1637f4:16ffa4 \
	  1909:1904:19cdda:1a9586
# Its misses are 10.28's own steps and values, which trace C of 10.28 on 5
# GHz has too and b67 does as 10.10 does (the clock forced around each RF
# sequence, 0x1688, the 0x1140 block, 0x01b0, 0x01ce, 0x0313, the RF
# sequence's words, the layout of tables 0x10 and 0x11, the microcode's
# counters and words at 0x0082, 0x03f2 and in the PSM-X), and the noise
# state that trace D's up of 1909 keeps from the one before (0x02d1, 0x02d2,
# 0x0321 to 0x0336)
MIN_24 := 95.4
# The calibration after each up: the chanspec, the first and last seq, from
# the MAC's suspend to its enable. Its misses are 10.28's own steps around
# each RF sequence, as above
CALS_24 := 1001:34780:411f1 1006:c0742:ccdbb 100b:f9f39:1067b8 \
	   1803:136760:1433fb 1904:1719ea:17e8af 1909:1aafcd:1b7c6a
MIN_24_CAL := 96.5
# Trace D of the same firmware and board, in the file EFW24_D names: the
# channels and 40 MHz centres that trace A lacks, the ups and calibrations
# as above. make gen24 needs both traces
EFW24_D ?=
UPS_24_D := 1002:1001:26495:32c9c 1003:1002:60ac8:6d230 \
	    1004:1003:9a393:a6afd 1005:1004:d3a93:e01fd \
	    1007:1006:147aac:15420c 1008:1007:180994:18d0fe \
	    1009:1008:1b8b57:1c52bf 100a:1009:1f1007:1fd76d \
	    1805:100b:2fd1c9:30997c 1806:1805:3370c4:343872 \
	    1807:1806:3705bd:37cd6b 1808:1807:3aab92:3b7340 \
	    1809:1808:3e526d:3f1a1d 1903:1809:41dc7f:42a431 \
	    1908:1903:4576bb:463e6f 1909:1908:491761:49df93 \
	    1904:1909:4cc0c8:4d8879 1006:1005:10d813:119f79
CALS_24_D := 1002:3467c:410e1 1003:6ec13:7b68a 1004:a84e0:b4b0d \
	     1005:e1bdc:ee5d9 1007:155bec:1621eb 1008:18eae0:19aeeb \
	     1009:1c6ca3:1d3478 100a:1ff150:20b5af 1805:30b3c0:318263 \
	     1806:3452b4:352149 1807:37e7b0:38b5a5 1808:3b8d7e:3c5c13 \
	     1809:3f3463:3ffdfc 1903:42be7a:4388bf 1908:4658b4:472791 \
	     1909:49fa2c:4ac67f 1904:4da2be:4e6415 1006:11b95d:1283d4

# Trace G2 of the RT-AC86U's own firmware 10.10.122.20 on its 2.4 GHz radio,
# in the file EFW24_G2 names: the ups of 12/20, 13/20, 8+/40, 12-/40, 9+/40
# and 13-/40, which 10.28.2 refuses, as above. make gen24 takes only their
# rows: on the chanspecs of A and D, G2 has the same rows, but other tables
# (another firmware and board)
EFW24_G2 ?=
UPS_24_G2 := 100c:100b:c952a:d5bb1 100d:100c:ffcaa:10c339 \
	     180a:100d:134867:140ed9 190a:180a:16ac1e:177357 \
	     180b:190a:1a2a1d:1af094 190b:180b:1d7f5e:1e469b

# Trace E of the same firmware and board, in the file EFW24_E names: a
# station's passive scans of 1 to 11. Its switches, from the chanspec's
# write to the MAC's enable. The switch back to 1 after a scan is the full
# one b67 does; its misses are 10.28's own, as above, and values the
# firmware keeps per boot (tables 0x46 and 0x145 to 0x1a7)
EFW24_E ?=
SWS_24_E := 1001:100b:62589:68a34 1001:100b:b37b0:b9c5b \
	    1001:1006:11f6fc:125b22
MIN_24_SW := 93.9
# The switches within a scan skip the RX gain tables' reload and the AGC's
# second setting (3500 ops less); b67 does not: they show the other channels
SCANS_24_E := 1002:1001:25ffe:2b45a 1006:1005:3e1a6:435bc \
	      100b:100a:5c41b:61831
MIN_24_SCAN := 92.1

# Trace I, the RT-AC86U's 5 GHz radio with 10.28.2 as a station of a 160 MHz
# AP (asus-rt-ac86u efw-5g-sta160, sta-160-1), in the file EFW160 names: the
# switch from 36/20 to 36/160, one back to 40/20, and the calibration at 160
# MHz. The misses are 10.28's own, as its switches within 20 MHz have them, and
# the board's data (85.6% with its NVRAM file)
EFW160 ?=
SWS_160 := e832:d024:37499:3e68c d028:e832:50370:56316
MIN_160_SW := 81.6
CALS_160 := e832:e832:3ef4f:4aa88
MIN_160_CAL := 97.3
# A wrong half, row or core moves the score by less than those misses. So all
# that is written to these too: the PLLs, each core's LO, resamplers and
# 0x1636, and what the calibration measured
REGS_160_SW := R:800-bff R+:044-061 R+:0b1-0b1 R+:0c1-0c1 R+:0ca-0ca \
	       P+:602-607 P+:1636-1637 P+:1750-1755 P:262-262 P:1260-1260
REGS_160_CAL := P+:6a0-6ae P+:645-645 P+:64c-64c P+:6b6-6b6

# The least score of a segment, in percent of the capture's ops: an ap's
# misses are the values an AP that runs has measured, a switch's and a
# cal's those the firmware derives from its own estimates
MIN_init := 99.9
MIN_switch := 99.9
MIN_ap := 99.3
MIN_cal := 99.9
# The MAC's up: all but the address and the firmware's own state in shared
# memory (lmac.c), 121 ops
MIN_macup := 95.0

.PHONY: check-guard check-24 check-24-sw check-160 check gen gen24 clean
check: b67-phy-ac $(OPS) check-guard $(if $(EFW24),check-24) \
	$(if $(EFW24_E),check-24-sw) $(if $(EFW160),check-160)
	@fail=0; for s in $(SEGMENTS); do \
	    set -- $$(echo $$s | tr : ' '); \
	    ops=$(B)/$$5.ops; \
	    python3 trace.py oracle $$ops $$6 $$7 $(B)/$$1.oracle && \
	    python3 trace.py cut $$ops $$6 $$7 $(B)/$$1.want && \
	    { ./b67-phy-ac $(B)/$$1.oracle \
		$$(case $$2 in ap) echo init;; apr) echo init-radar;; \
		*) echo $$2;; esac) $$3 $$4 \
		> $(B)/$$1.raw || true; } && \
	    python3 trace.py ops $(B)/$$1.raw $(B)/$$1.ops && \
	    python3 trace.py cut $(B)/$$1.ops 0 ffffffff $(B)/$$1.got && \
	    printf '%-10s ' $$1 && \
	    python3 trace.py score $(B)/$$1.want $(B)/$$1.got \
		--min $$(case $$2 in init) echo $(MIN_init);; \
			ap|apr) echo $(MIN_ap);; cal|temp|macen) echo $(MIN_cal);; \
			macup) echo $(MIN_macup);; \
			*) echo $(MIN_switch);; esac) \
		|| fail=1; \
	done; exit $$fail

# Each item: the decoded capture, the prefix of its files, then as UPS_24
UPS_24_ALL := $(UPS_24:%=efw24:24:%) \
	      $(if $(EFW24_D),$(UPS_24_D:%=efw24d:24d:%))
CALS_24_ALL := $(CALS_24:%=efw24:cal24:%) \
	       $(if $(EFW24_D),$(CALS_24_D:%=efw24d:cal24d:%))

check-24: b67-phy-ac $(B)/efw24.ops $(if $(EFW24_D),$(B)/efw24d.ops)
	@fail=0; for s in $(UPS_24_ALL); do \
	    set -- $$(echo $$s | tr : ' '); \
	    ops=$(B)/$$1.ops; f=$(B)/$$2-$$3; \
	    python3 trace.py oracle $$ops $$5 $$6 $$f.oracle && \
	    python3 trace.py cut $$ops $$5 $$6 $$f.want && \
	    { ./b67-phy-ac $$f.oracle init $$3 $$4 > $$f.raw || true; } && \
	    python3 trace.py ops $$f.raw $$f.ops && \
	    python3 trace.py cut $$f.ops 0 ffffffff $$f.got && \
	    printf '%-10s ' up$$2-$$3 && \
	    python3 trace.py score $$f.want $$f.got --min $(MIN_24) || fail=1; \
	done; \
	for s in $(CALS_24_ALL); do \
	    set -- $$(echo $$s | tr : ' '); \
	    ops=$(B)/$$1.ops; f=$(B)/$$2-$$3; \
	    python3 trace.py oracle $$ops $$4 $$5 $$f.oracle && \
	    python3 trace.py cut $$ops $$4 $$5 $$f.want && \
	    { ./b67-phy-ac $$f.oracle cal $$3 $$3 > $$f.raw || true; } && \
	    python3 trace.py ops $$f.raw $$f.ops && \
	    python3 trace.py cut $$f.ops 0 ffffffff $$f.got && \
	    printf '%-10s ' $$2-$$3 && \
	    python3 trace.py score $$f.want $$f.got --min $(MIN_24_CAL) || fail=1; \
	done; exit $$fail

SWS_24_ALL := $(SWS_24_E:%=sw24e:$(MIN_24_SW):%) \
	      $(SCANS_24_E:%=scan24e:$(MIN_24_SCAN):%)

check-24-sw: b67-phy-ac $(B)/efw24e.ops
	@fail=0; for s in $(SWS_24_ALL); do \
	    set -- $$(echo $$s | tr : ' '); \
	    ops=$(B)/efw24e.ops; f=$(B)/$$1-$$3-$$5; \
	    python3 trace.py oracle $$ops $$5 $$6 $$f.oracle && \
	    python3 trace.py cut $$ops $$5 $$6 $$f.want && \
	    { ./b67-phy-ac $$f.oracle switch $$3 $$4 > $$f.raw || true; } && \
	    python3 trace.py ops $$f.raw $$f.ops && \
	    python3 trace.py cut $$f.ops 0 ffffffff $$f.got && \
	    printf '%-10s ' $$1-$$3 && \
	    python3 trace.py score $$f.want $$f.got --min $$2 || fail=1; \
	done; exit $$fail

check-160: b67-phy-ac $(B)/efw160.ops
	@fail=0; ops=$(B)/efw160.ops; \
	for s in $(SWS_160:%=sw160:switch:$(MIN_160_SW):%) \
		 $(CALS_160:%=cal160:cal:$(MIN_160_CAL):%); do \
	    set -- $$(echo $$s | tr : ' '); \
	    f=$(B)/$$1-$$4-$$6; \
	    python3 trace.py oracle $$ops $$6 $$7 $$f.oracle && \
	    python3 trace.py cut $$ops $$6 $$7 $$f.want && \
	    { ./b67-phy-ac $$f.oracle $$2 $$4 $$5 > $$f.raw || true; } && \
	    python3 trace.py ops $$f.raw $$f.ops && \
	    python3 trace.py cut $$f.ops 0 ffffffff $$f.got && \
	    printf '%-10s ' $$1-$$4 && \
	    python3 trace.py score $$f.want $$f.got --min $$3 && \
	    printf '%-10s ' $$1-$$4 && \
	    python3 trace.py writes $$f.want $$f.got \
		$$(case $$2 in cal) echo $(REGS_160_CAL);; \
			*) echo $(REGS_160_SW);; esac) || fail=1; \
	done; exit $$fail

# The chanspec, first and last seq of each up of the traces
gen24: $(B)/efw24.ops $(B)/efw24d.ops $(B)/efw24g2.ops
	python3 gen24.py $(B)/efw24.ops $(REPO) \
	    $(foreach u,$(UPS_24),$(word 1,$(subst :, ,$(u))):$(word 3,$(subst :, ,$(u))):$(word 4,$(subst :, ,$(u)))) \
	    $(B)/efw24d.ops \
	    $(foreach u,$(UPS_24_D),$(word 1,$(subst :, ,$(u))):$(word 3,$(subst :, ,$(u))):$(word 4,$(subst :, ,$(u)))) \
	    --rows $(B)/efw24g2.ops \
	    $(foreach u,$(UPS_24_G2),$(word 1,$(subst :, ,$(u))):$(word 3,$(subst :, ,$(u))):$(word 4,$(subst :, ,$(u))))

$(B)/efw24.ops: $(EFW24) | $(B)
	python3 trace.py ops $< $@

$(B)/efw24d.ops: $(EFW24_D) | $(B)
	python3 trace.py ops $< $@

$(B)/efw24g2.ops: $(EFW24_G2) | $(B)
	python3 trace.py ops $< $@

$(B)/efw24e.ops: $(EFW24_E) | $(B)
	python3 trace.py ops $< $@

$(B)/efw160.ops: $(EFW160) | $(B)
	python3 trace.py ops $< $@

# The state guards (phy_ac.h): a call in the wrong state touches nothing
check-guard: b67-phy-ac
	@out=$$(./b67-phy-ac /dev/null guard 0 0 2>/dev/null) && \
	    test -z "$$out" && echo "guard      the wrong state touches nothing"

# The aps are efw-sites' INITs
gen: $(B)/sites.json
	python3 gen.py $< $(REPO)

# The sites of the captures, from trace-tools' efw-sites
$(B)/sites.json: $(EFW)/$(CAPTURE).txt.gz \
		 $(foreach s,$(APS),$(EFW)/$(word 5,$(subst :, ,$(s))).txt.gz) | $(B)
	PYTHONPATH=$(TRACE_TOOLS)/src python3 -m b43trace.analysis.efw_sites \
	    $(EFW)/$(CAPTURE).txt.gz $@ \
	    $(foreach s,$(APS),$(EFW)/$(word 5,$(subst :, ,$(s))).txt.gz:$(word 3,$(subst :, ,$(s))):$(word 6,$(subst :, ,$(s))):$(word 7,$(subst :, ,$(s))))

$(B)/%.ops: $(EFW)/%.txt.gz
	@mkdir -p $(dir $@)
	python3 trace.py ops $< $@

b67-phy-ac: $(OBJS)
	gcc -no-pie -o $@ $(OBJS)

$(B)/%.o: $(REPO)/b67-next/%.c $(wildcard $(REPO)/b67-next/*.h) | $(B)
	gcc $(KFLAGS) -c $< -o $@

# The parser as a bcma build has it (Kbuild: CONFIG_B43_NEXT_BCMA)
$(B)/bcm47xx_sprom.o: $(REPO)/nvram/bcm47xx_sprom.c $(REPO)/nvram/bcm47xx_sprom.h | $(B)
	gcc $(KFLAGS) -DCONFIG_B43_NEXT_BCMA -Wno-error=format-overflow \
	    -Wno-error=format-truncation -c $< -o $@

$(B)/bus.o: bus.c harness.h | $(B)
	gcc $(KFLAGS) -DCONFIG_B43_NEXT_BCMA -I. -c $< -o $@

$(B)/kshim.o: kshim.c harness.h | $(B)
	gcc $(KFLAGS) -c $< -o $@

$(B)/user.o: user.c harness.h | $(B)
	gcc $(UFLAGS) -c $< -o $@

$(B):
	mkdir -p $@

clean:
	rm -rf $(B) b67-phy-ac
