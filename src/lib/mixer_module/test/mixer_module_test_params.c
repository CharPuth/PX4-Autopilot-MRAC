// 仅由 BUILD_TESTING 的参数扫描收录；独立前缀避免覆盖真实 PWM_MAIN 参数。

/**
 * Mixer range test channel 2 minimum.
 *
 * @group Unit Testing
 */
PARAM_DEFINE_INT32(MIX_TEST_MIN2, 1400);

/**
 * Mixer range test channel 2 maximum.
 *
 * @group Unit Testing
 */
PARAM_DEFINE_INT32(MIX_TEST_MAX2, 1600);

/**
 * Mixer range test reversal mask.
 *
 * @group Unit Testing
 */
PARAM_DEFINE_INT32(MIX_TEST_REV, 0);
