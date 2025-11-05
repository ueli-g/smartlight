#include <lp55231.h>
#include <cmath>
#include <algorithm>
#include <vector>

#include "cmsis_os.h"
#include "bma400.h"
#include "main.h"

void delay_ms(uint32_t period)
{
	osDelay(period);
};

/*static const uint16_t otherledprogram[] = {
	39821,
40079,
40845,
40968,
40846,
40968,
40847,
40968,
1279,
1370,
1114,
2047,
40968,
7,
57,
449
};*/

extern osMessageQueueId_t imuDataQueue2Handle;
extern osEventFlagsId_t batteryLowHandle;

static const uint8_t REG_MASTER_FADE_1 = 0x48;

typedef enum {
		INI,
		RUN,
		ERR,
		OFF
} state;

class myLp55231: public Lp55231Engines{
	public:
		myLp55231(I2C_HandleTypeDef* intf, intf_write_read_p readp, intf_write_read_p writep) {
			_intf = intf;
			_readp = readp;
			_writep = writep;
			_state = INI;
		};

		void tick() {
				switch(_state) {
								case INI: { _state = RUN; setup(); break; }
								case RUN: { run(); break; }
								case ERR: { reset(); break; }
								case OFF: { break; }
								default: { _state = ERR; }
				}
		}

		void set_power(int16_t x, int16_t y, int16_t z) {
			const uint8_t NARGS = 3;
			int16_t int_powers[NARGS] = {(int16_t)abs(x), (int16_t)abs(y), (int16_t)abs(z)};
			int16_t *min_int_power = std::min_element(int_powers, int_powers + NARGS);
			int16_t *max_int_power = std::max_element(int_powers, int_powers + NARGS);
			int16_t range = *max_int_power - *min_int_power;
			if (range == 0) { range = 1; };
			float inv_normalized_power = 255 / (float)range;
			for (int i = 0; i < NARGS; i++) {
				_power[i] = (uint8_t)( (int_powers[i] - *min_int_power) * inv_normalized_power );
			}
		}

		void may_reset() {
			if (_state > RUN) {
				reset();
			}
		}

		void should_disable() {
			if (_state != OFF ) {
				Disable();
			}
			_state = OFF;
		}

		I2C_HandleTypeDef* _intf;
		intf_write_read_p _readp;
		intf_write_read_p _writep;
		state _state;
		uint8_t cycle_counter = 0;
		std::vector<uint8_t> _power{0, 0, 0};

	protected:
		uint8_t ReadReg(uint8_t reg) override {
			uint8_t register_value;
			int8_t status = _readp(_intf, _address, reg, &register_value, 1);
			if ( status != 0) { _state = ERR; };
			return register_value;

		};
		void WriteReg(uint8_t reg, uint8_t val) override {
			int8_t status = _writep(_intf, _address, reg, &val, 1);
			if ( status != 0) { _state = ERR; };
		}

		void SetMasterFaders(uint8_t fade1, uint8_t fade2, uint8_t fade3) {
			uint8_t faders[3] = {fade1, fade2, fade3};
			int8_t status = _writep(_intf, _address, REG_MASTER_FADE_1, faders, 3);
			if ( status != 0) { _state = ERR; };
		}


		void setup() {
			Begin();
			//osDelay(10);
			Enable();
			for (int i = 0; i < 3; i++) {
				for (int j = 0; j < 3; j++) {
					uint8_t channel_number = 3*i + j;
					AssignChannelToMasterFader(channel_number, i);
					SetLogBrightness(channel_number, true);
					SetChannelPWM(channel_number, 255);
					//SetDriveCurrent(channel_number,255);
				}
			}
		}

		void run() {
			//HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
			for (int i = 0; i < 3; i++) {
				uint16_t accumulator = 15*_power[i] + cycle_counter;
				accumulator = accumulator / 16;
				uint8_t fader = (uint8_t)(accumulator & 0xFF);
				SetMasterFader(i, fader);
			}
			cycle_counter++;
		}


		void reset() {
			Disable();
			_state = INI;
		}
};


void run_led_task(I2C_HandleTypeDef* phi2c, intf_write_read_p pread, intf_write_read_p pwrite) {
	static myLp55231 led_driver(phi2c, pread, pwrite);
	led_driver.hal_delay = delay_ms;
	struct bma400_sensor_data rx_imu_data;
	while (1)
	{
		uint32_t flags = osEventFlagsGet(batteryLowHandle);
		if (flags == 1) {
			led_driver.should_disable();
		} else if (flags == 2) {
			led_driver.may_reset();
		}
		led_driver.tick();
		osStatus_t receive_status = osMessageQueueGet(imuDataQueue2Handle, (void*) &rx_imu_data, NULL, 1000);
		if (receive_status != osOK) {
			osDelay(1);
			led_driver.set_power(0, 0, 0);
		} else {
			led_driver.set_power(rx_imu_data.x, rx_imu_data.y, rx_imu_data.z);

		}
		//if (counter++ >  ) {
			//RCC->CFGR |= RCC_CFGR_STOPWUCK;
			//HAL_PWREx_EnterSTOP0Mode(PWR_STOPENTRY_WFI);
			//counter = 1500;
			//}
	}
};
