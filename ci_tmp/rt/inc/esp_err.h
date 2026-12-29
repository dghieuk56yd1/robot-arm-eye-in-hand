#pragma once
#include <cstdio>
#include <cstdlib>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERROR_CHECK(x) do{ int e_=(x); if(e_){ printf("ESP_ERROR_CHECK failed line %d: %s\n",__LINE__,#x); exit(3);} }while(0)
