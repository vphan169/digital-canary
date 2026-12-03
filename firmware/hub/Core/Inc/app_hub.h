/**
 * @file    app_hub.h
 * @brief   Hub application entry point. Call from the CubeMX default task
 *          after MX_LWIP_Init():   app_hub_start(); vTaskDelete(NULL);
 */
#ifndef APP_HUB_H
#define APP_HUB_H

void app_hub_start(void);

#endif
