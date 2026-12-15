cmake_minimum_required(VERSION 3.14.3)

add_library(DreamscapeClient
	STATIC
		"${DS_INCLUDE_PATH}/ds_client.h"
		ds_client.c
	)
add_library(Dreamscape::Client ALIAS DreamscapeClient)
target_link_libraries(DreamscapeClient
	PUBLIC
		Dreamscape::Base
		Dreamscape::Net
	)
