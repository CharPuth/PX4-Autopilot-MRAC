px4_add_module(
	MODULE drivers__spi5_pwm_out
	MAIN spi5_pwm_out
	SRCS
		SPI5PWMOut.cpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mixer_module
)
