cmake_minimum_required(VERSION 3.14.3)

add_library(DreamscapeNet
	STATIC
		"${DS_INCLUDE_PATH}/ds_socket.h"
		ds_socket.c
	)
add_library(Dreamscape::Net ALIAS DreamscapeNet)
target_link_libraries(DreamscapeNet
	PUBLIC
		Dreamscape::Base
	)
