/*
 * BMAWrapper.h
 *
 *  Created on: Sep 18, 2019
 *      Author: ueli
 */

#ifndef BMAWRAPPER_H_
#define BMAWRAPPER_H_

#ifdef __cplusplus
extern "C" {
#endif

//#include "main.h"
#include "bma400.h"

int8_t bma400_setup(void *intf_ptr, bma400_com_fptr_t read, bma400_com_fptr_t write, bma400_delay_fptr_t delay, struct bma400_dev *dev);

#ifdef __cplusplus
}
#endif

#endif /* BMAWRAPPER_H_ */
