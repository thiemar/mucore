FAMILY := sg2002
# SiP DDR3 configuration trained by µBL on cold boot (see µBL docs/sg2002-ddr.md);
# pass DDR_CFG=none to build without DDR training.
DDR_PLATFORM := cv181x
DDR_CFG ?= ddr3_1866_x16
