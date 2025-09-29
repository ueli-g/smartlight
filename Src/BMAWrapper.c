#include "BMAWrapper.h"

int8_t bma400_setup(bma400_com_fptr_t read, bma400_com_fptr_t write, bma400_delay_fptr_t delay, struct bma400_dev *bma) {
	bma->intf_ptr = NULL; /* To attach your interface device reference */
	bma->delay_ms = delay;
	bma->dev_id = BMA400_I2C_ADDRESS_SDO_LOW;
	bma->read = read;
	bma->write = write;
	bma->intf = BMA400_I2C_INTF;

	int8_t bma400_status;

	bma400_status = bma400_init(bma);
	bma400_status = bma400_soft_reset(bma);

	/* Select the type of configuration to be modified */
	struct bma400_sensor_conf conf[2];
	conf[0].type = BMA400_ACCEL;
	conf[1].type = BMA400_GEN1_INT;
	/* Get the accelerometer configurations which are set in the sensor */
	bma400_status = bma400_get_sensor_conf(conf, 2, bma);

	struct bma400_device_conf dev_conf[1];
	bma400_status = bma400_get_device_conf(dev_conf, 1, bma);

	bma400_status = bma400_set_power_mode(BMA400_NORMAL_MODE, bma);

	/* Modify the desired configurations as per macros
	 * available in bma400_defs.h file */
	conf[0].param.accel.odr = BMA400_ODR_100HZ;
	conf[0].param.accel.osr = BMA400_ACCEL_OSR_SETTING_3;
	conf[0].param.accel.range = BMA400_4G_RANGE;
	conf[0].param.accel.data_src = BMA400_DATA_SRC_ACCEL_FILT_1;

	conf[1].param.gen_int.gen_int_thres = 4;
	conf[1].param.gen_int.gen_int_dur = 3;
	conf[1].param.gen_int.axes_sel = BMA400_XYZ_AXIS_EN;
	conf[1].param.gen_int.data_src = BMA400_DATA_SRC_ACC_FILT2;
	conf[1].param.gen_int.criterion_sel = BMA400_ACTIVITY_INT;
	conf[1].param.gen_int.evaluate_axes = BMA400_ANY_AXES_INT;
	conf[1].param.gen_int.ref_update = BMA400_LP_EVERY_TIME_UPDATE;
	conf[1].param.gen_int.hysteresis = BMA400_HYST_24_MG;
	conf[1].param.gen_int.int_chan = BMA400_INT_CHANNEL_1;

	dev_conf[0].type = BMA400_INT_PIN_CONF;
	dev_conf[0].param.int_conf.int_chan = BMA400_INT_CHANNEL_1;
	dev_conf[0].param.int_conf.pin_conf = BMA400_INT_PUSH_PULL_ACTIVE_1;

	/* Set the desired configurations to the sensor */
	bma400_status = bma400_set_sensor_conf(conf, 2, bma);
	bma400_status = bma400_set_device_conf(dev_conf, 1, bma);

	struct bma400_int_enable activity_interrupt;
	activity_interrupt.type = BMA400_GEN1_INT_EN;
	activity_interrupt.conf = BMA400_ENABLE;

	bma400_status = bma400_enable_interrupt(&activity_interrupt, 1, bma);

	bma->delay_ms(1);

	struct bma400_sensor_data data;
	bma400_status = bma400_get_accel_data(BMA400_DATA_SENSOR_TIME, &data, bma);

	if (bma400_status < BMA400_OK) {
			for (int it = 0; it < -bma400_status; it++) {
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
				HAL_Delay(1000);
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
				HAL_Delay(1000);
			}
		}
		if (bma400_status == BMA400_OK) {
			for (int it = 0; it < 3; it++) {
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
				HAL_Delay(200);
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
				HAL_Delay(200);
			}
		}

	return 0;
}


