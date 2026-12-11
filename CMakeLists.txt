file(READ "${CMAKE_CURRENT_LIST_DIR}/pack.json" PACK_JSON)
string(JSON PACK_NAME GET "${PACK_JSON}" name)

foreach(_dep IN ITEMS rigPlotComponent rigVectorEditor)
	if(NOT TARGET ${_dep})
		if(DEFINED RIGKIT_ROOT AND NOT RIGKIT_ROOT STREQUAL "")
			set(_dir "${RIGKIT_ROOT}/packs/${_dep}")
		else()
			set(_dir "${CMAKE_SOURCE_DIR}/packs/${_dep}")
		endif()
		if(EXISTS "${_dir}/CMakeLists.txt")
			add_subdirectory("${_dir}" "${CMAKE_BINARY_DIR}/packs/${_dep}")
		endif()
	endif()
endforeach()

# Vendored dxflib (GPL-2.0-or-later) - never formatted, never widened.
set(_dxflib_dir "${CMAKE_CURRENT_LIST_DIR}/third_party/dxflib")
if(NOT TARGET dxflib)
	add_library(dxflib STATIC
		"${_dxflib_dir}/dl_dxf.cpp"
		"${_dxflib_dir}/dl_writer_ascii.cpp"
	)
	target_include_directories(dxflib PUBLIC $<BUILD_INTERFACE:${_dxflib_dir}>)
	set_target_properties(dxflib PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

add_library(${PACK_NAME} STATIC
	src/rigDxf.cpp
	src/rigDxf.h
	src/DxfAdapter.cpp
	src/DxfDocument.h
	src/DxfDocumentOps.cpp
	src/DxfEntityGeom.cpp
	src/DxfInternal.h
	src/DxfLoader.cpp
	src/DxfLoader.h
	src/DxfPathPromote.cpp
	src/DxfThumbnail.cpp
	src/DxfThumbnail.h
	src/DxfWriter.cpp
	src/PlotDxfFormats.cpp
	src/PlotDxfFormats.h
)
target_link_libraries(${PACK_NAME} PUBLIC rigkit)
target_link_libraries(${PACK_NAME} PRIVATE dxflib)
if(TARGET rigPlotComponent)
	target_link_libraries(${PACK_NAME} PUBLIC rigPlotComponent)
endif()
if(TARGET rigVectorEditor)
	target_link_libraries(${PACK_NAME} PUBLIC rigVectorEditor)
endif()
# CArc / CEllipse / CSpline / verticesOf - normally reached through rigPlotComponent.
if(TARGET rigComponent)
	target_link_libraries(${PACK_NAME} PUBLIC rigComponent)
endif()
target_include_directories(${PACK_NAME} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>
)
target_include_directories(${PACK_NAME} PRIVATE
	${_dxflib_dir}
)
# File-browser Icons decoder is ImGui chrome only; keep IO pack linkable without UI.
if(TARGET rigImGui)
	target_link_libraries(${PACK_NAME} PRIVATE rigImGui)
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/dxf_smoke.cpp")
	add_executable(dxf_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/dxf_smoke.cpp")
	target_link_libraries(dxf_smoke PRIVATE ${PACK_NAME})
endif()
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/dxf_inspect.cpp")
	add_executable(dxf_inspect "${CMAKE_CURRENT_LIST_DIR}/tools/dxf_inspect.cpp")
	target_link_libraries(dxf_inspect PRIVATE ${PACK_NAME})
endif()

message(STATUS "Configured pack: ${PACK_NAME} (DXF read/write via dxflib)")

