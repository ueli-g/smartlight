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

typedef enum {
		INI,
		RUN,
		ERR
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
								case ERR: { teardown(); break; }
								default: { _state = ERR; }
				}
		}

		void set_power(int16_t x, int16_t y, int16_t z) {
			std::vector<float> power{abs(x), abs(y), abs(z)};
			float max_power = *std::max_element(power.begin(), power.end());
			if (max_power == 0) { max_power = 1; };
			for (int i = 0; i < power.size(); i++) {
				power[i] = power[i] / max_power;
			}
			for (int i = 0; i < _power.size(); i++) {
				_power[i] = (uint8_t)( 255 * power[i]);
			}
			//cycle_counter = 0;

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



		void setup() {
			Begin();
			osDelay(10);
			Enable();
			for (int i = 0; i < 3; i++) {
				AssignChannelToMasterFader(3*i+0, i);
				AssignChannelToMasterFader(3*i+1, i);
				AssignChannelToMasterFader(3*i+2, i);
			}

			for (uint8_t it = 0; it < 9; it++) {
				SetLogBrightness(it, true);
			}


			for (int i = 0; i < 9; i++) {
				SetChannelPWM(i, 1);
			}

		}

		void run() {
			SetMasterFader(0, _power[0]/2 + cycle_counter/2);
			SetMasterFader(1, _power[1]/2 + cycle_counter/2);
			SetMasterFader(2, _power[2]/2 + cycle_counter/2);
			cycle_counter++;
		}

		void teardown() {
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
		led_driver.tick();
		osStatus_t receive_status = osMessageQueueGet(imuDataQueue2Handle, (void*) &rx_imu_data, NULL, 0);
		led_driver.set_power(rx_imu_data.x, rx_imu_data.y, rx_imu_data.z);
		osDelay(1);
		//if (counter++ >  ) {


			//RCC->CFGR |= RCC_CFGR_STOPWUCK;
			//HAL_PWREx_EnterSTOP0Mode(PWR_STOPENTRY_WFI);
			//counter = 1500;
			//}

	}
};
