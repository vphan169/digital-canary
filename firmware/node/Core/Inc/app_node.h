/**
 * @file    app_node.h
 * @brief   Sensor node application entry point.
 *
 * Call app_node_start() from the CubeMX default task AFTER MX_LWIP_Init():
 *
 *   void StartDefaultTask(void *argument)
 *   {
 *     MX_LWIP_Init();
 *     /. USER CODE BEGIN 5 ./
 *     app_node_start();
 *     vTaskDelete(NULL);
 *     /. USER CODE END 5 ./
 *   }
 */
#ifndef APP_NODE_H
#define APP_NODE_H

void app_node_start(void);

#endif
