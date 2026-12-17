sh4_ss = ss.source_set()
sh4_ss.add(when: 'CONFIG_SH7750', if_true: files(
  'sh7750.c',
  'sh7750_regnames.c',
))
sh4_ss.add(when: 'CONFIG_R2D', if_true: files('r2d.c'))
sh4_ss.add(when: 'CONFIG_SH7785', if_true: files('sh7785.c'))
sh4_ss.add(when: 'CONFIG_SH7785LCR', if_true: files('sh7785lcr.c'))
sh4_ss.add(when: 'CONFIG_BMW_CIC', if_true: files('bmw_cic.c', 'bmw_cic_fpga.c', 'bmw_cic_dm642.c'))
sh4_ss.add(when: 'CONFIG_BMW_COMBOX', if_true: files('bmw_combox.c', 'bmw_combox_fpga.c'))

hw_arch += {'sh4': sh4_ss}
