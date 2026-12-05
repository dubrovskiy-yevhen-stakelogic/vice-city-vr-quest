#include "xr_vulkan_session.h"
#include "platform_android.h"
// For the game camera's view window, which the Im2D plane must match.
#include "android.h"

#include <android_native_app_glue.h>
#include <vulkan/vulkan.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <vector>

static const uint32_t kBringupVertSpv[] =
#include "bringup_vert.h"
;
static const uint32_t kBringupFragSpv[] =
#include "bringup_frag.h"
;

#define XR_CHECK(expr, what) \
	do { \
		XrResult xrCheckResult = (expr); \
		if(XR_FAILED(xrCheckResult)){ \
			LOGE("%s failed: %d", what, (int)xrCheckResult); \
			return false; \
		} \
	} while(0)

#define VK_CHECK(expr, what) \
	do { \
		VkResult vkCheckResult = (expr); \
		if(vkCheckResult != VK_SUCCESS){ \
			LOGE("%s failed: %d", what, (int)vkCheckResult); \
			return false; \
		} \
	} while(0)

namespace xrvk {
namespace {

static constexpr float kTargetDisplayRefreshRateHz = 72.0f;

// ---------------------------------------------------------------------------
// Minimal column-major 4x4 maths. Column-major is what GLSL consumes directly,
// so the uniform block needs no transpose on upload.
// ---------------------------------------------------------------------------

struct Mat4 { float m[16]; };

Mat4
identity(void)
{
	Mat4 r = {};
	r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
	return r;
}

Mat4
multiply(const Mat4 &a, const Mat4 &b)
{
	Mat4 r;
	for(int col = 0; col < 4; col++)
		for(int row = 0; row < 4; row++){
			float sum = 0.0f;
			for(int k = 0; k < 4; k++)
				sum += a.m[k*4 + row] * b.m[col*4 + k];
			r.m[col*4 + row] = sum;
		}
	return r;
}

// Asymmetric off-axis projection for a Vulkan clip volume: depth 0..1 and a
// downward Y axis. The four OpenXR angles are signed half-angles from the
// view direction, so tangents cannot be assumed symmetric on Quest optics.
Mat4
projectionFromFov(const XrFovf &fov, float nearZ, float farZ)
{
	const float tanLeft = tanf(fov.angleLeft);
	const float tanRight = tanf(fov.angleRight);
	const float tanUp = tanf(fov.angleUp);
	const float tanDown = tanf(fov.angleDown);

	const float tanWidth = tanRight - tanLeft;
	const float tanHeight = tanDown - tanUp;	// flipped for Vulkan

	Mat4 r = {};
	r.m[0]  = 2.0f / tanWidth;
	r.m[5]  = 2.0f / tanHeight;
	r.m[8]  = (tanRight + tanLeft) / tanWidth;
	r.m[9]  = (tanUp + tanDown) / tanHeight;
	r.m[10] = -farZ / (farZ - nearZ);
	r.m[11] = -1.0f;
	r.m[14] = -(farZ * nearZ) / (farZ - nearZ);
	return r;
}

// Rigid inverse of the view pose: transpose the rotation, then rotate the
// negated translation by it.
Mat4
viewFromPose(const XrPosef &pose)
{
	const XrQuaternionf &q = pose.orientation;
	const float x = q.x, y = q.y, z = q.z, w = q.w;

	const float r00 = 1.0f - 2.0f*(y*y + z*z);
	const float r01 = 2.0f*(x*y - z*w);
	const float r02 = 2.0f*(x*z + y*w);
	const float r10 = 2.0f*(x*y + z*w);
	const float r11 = 1.0f - 2.0f*(x*x + z*z);
	const float r12 = 2.0f*(y*z - x*w);
	const float r20 = 2.0f*(x*z - y*w);
	const float r21 = 2.0f*(y*z + x*w);
	const float r22 = 1.0f - 2.0f*(x*x + y*y);

	const float px = pose.position.x, py = pose.position.y, pz = pose.position.z;

	Mat4 r = {};
	// Transposed rotation, written column-major.
	r.m[0] = r00; r.m[1] = r01; r.m[2] = r02;
	r.m[4] = r10; r.m[5] = r11; r.m[6] = r12;
	r.m[8] = r20; r.m[9] = r21; r.m[10] = r22;
	r.m[12] = -(r00*px + r10*py + r20*pz);
	r.m[13] = -(r01*px + r11*py + r21*pz);
	r.m[14] = -(r02*px + r12*py + r22*pz);
	r.m[15] = 1.0f;
	return r;
}

// Rigid head transform from a pose: rotation, then translation.
Mat4
worldFromPose(const XrPosef &pose)
{
	const XrQuaternionf &q = pose.orientation;
	const float x = q.x, y = q.y, z = q.z, w = q.w;

	Mat4 r = {};
	r.m[0] = 1.0f - 2.0f*(y*y + z*z);
	r.m[1] = 2.0f*(x*y + z*w);
	r.m[2] = 2.0f*(x*z - y*w);
	r.m[4] = 2.0f*(x*y - z*w);
	r.m[5] = 1.0f - 2.0f*(x*x + z*z);
	r.m[6] = 2.0f*(y*z + x*w);
	r.m[8] = 2.0f*(x*z + y*w);
	r.m[9] = 2.0f*(y*z - x*w);
	r.m[10] = 1.0f - 2.0f*(x*x + y*y);
	r.m[12] = pose.position.x;
	r.m[13] = pose.position.y;
	r.m[14] = pose.position.z;
	r.m[15] = 1.0f;
	return r;
}

// Maps screen pixel coordinates onto a quad of the given size, centred a fixed
// distance ahead of the head. Screen Y grows downward, hence the negative Y
// scale; the plane sits at -Z because that is forward in OpenXR view space.
Mat4
im2dPlane(const XrPosef &headPose, float screenWidth, float screenHeight,
          float distance, float planeWidth, float planeHeight)
{
	Mat4 plane = {};
	plane.m[0] = screenWidth > 0.0f ? planeWidth / screenWidth : 0.0f;
	plane.m[5] = screenHeight > 0.0f ? -planeHeight / screenHeight : 0.0f;
	plane.m[10] = 1.0f;
	plane.m[12] = -planeWidth * 0.5f;
	plane.m[13] = planeHeight * 0.5f;
	plane.m[14] = -distance;
	plane.m[15] = 1.0f;

	return multiply(worldFromPose(headPose), plane);
}

Mat4
translationScale(float tx, float ty, float tz, float sx, float sy, float sz)
{
	Mat4 r = identity();
	r.m[0] = sx; r.m[5] = sy; r.m[10] = sz;
	r.m[12] = tx; r.m[13] = ty; r.m[14] = tz;
	return r;
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

struct Vertex { float position[3]; float normal[3]; };

const Vertex kCubeVertices[] = {
	// +X
	{{ 0.5f,-0.5f,-0.5f},{ 1, 0, 0}}, {{ 0.5f, 0.5f,-0.5f},{ 1, 0, 0}},
	{{ 0.5f, 0.5f, 0.5f},{ 1, 0, 0}}, {{ 0.5f,-0.5f, 0.5f},{ 1, 0, 0}},
	// -X
	{{-0.5f,-0.5f, 0.5f},{-1, 0, 0}}, {{-0.5f, 0.5f, 0.5f},{-1, 0, 0}},
	{{-0.5f, 0.5f,-0.5f},{-1, 0, 0}}, {{-0.5f,-0.5f,-0.5f},{-1, 0, 0}},
	// +Y
	{{-0.5f, 0.5f,-0.5f},{ 0, 1, 0}}, {{-0.5f, 0.5f, 0.5f},{ 0, 1, 0}},
	{{ 0.5f, 0.5f, 0.5f},{ 0, 1, 0}}, {{ 0.5f, 0.5f,-0.5f},{ 0, 1, 0}},
	// -Y
	{{-0.5f,-0.5f, 0.5f},{ 0,-1, 0}}, {{-0.5f,-0.5f,-0.5f},{ 0,-1, 0}},
	{{ 0.5f,-0.5f,-0.5f},{ 0,-1, 0}}, {{ 0.5f,-0.5f, 0.5f},{ 0,-1, 0}},
	// +Z
	{{-0.5f,-0.5f, 0.5f},{ 0, 0, 1}}, {{ 0.5f,-0.5f, 0.5f},{ 0, 0, 1}},
	{{ 0.5f, 0.5f, 0.5f},{ 0, 0, 1}}, {{-0.5f, 0.5f, 0.5f},{ 0, 0, 1}},
	// -Z
	{{ 0.5f,-0.5f,-0.5f},{ 0, 0,-1}}, {{-0.5f,-0.5f,-0.5f},{ 0, 0,-1}},
	{{-0.5f, 0.5f,-0.5f},{ 0, 0,-1}}, {{ 0.5f, 0.5f,-0.5f},{ 0, 0,-1}},
};

const uint16_t kCubeIndices[] = {
	 0, 1, 2,  0, 2, 3,      4, 5, 6,  4, 6, 7,
	 8, 9,10,  8,10,11,     12,13,14, 12,14,15,
	16,17,18, 16,18,19,     20,21,22, 20,22,23,
};

struct PushConstants { Mat4 model; float tint[4]; };

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

struct SwapchainImage
{
	VkImage image;
	VkImageView view;
	VkFramebuffer framebuffer;
	VkCommandBuffer commandBuffer;
	VkFence fence;
	VkBuffer uniformBuffer;
	VkDeviceMemory uniformMemory;
	void *uniformMapped;
	VkDescriptorSet descriptorSet;
};

struct State
{
	XrInstance instance = XR_NULL_HANDLE;
	XrSystemId systemId = XR_NULL_SYSTEM_ID;
	XrSession session = XR_NULL_HANDLE;
	XrSpace space = XR_NULL_HANDLE;
	XrSessionState sessionState = XR_SESSION_STATE_UNKNOWN;
	bool running = false;
	bool exitRequested = false;

	XrViewConfigurationView viewConfigs[2];
	// STAGE is preferred because a standing game wants a floor-relative origin,
	// but it depends on a configured play area and stops reporting a valid
	// position without one. LOCAL always tracks, so it is kept as a fallback.
	XrSpace localSpace = XR_NULL_HANDLE;
	XrSpace viewSpace = XR_NULL_HANDLE;

	// Head-locked UI overlay quad. The swapchain is allocated for the largest
	// menu; a smaller imageRect carries the compact diagnostic/settings strip.
	XrSwapchain debugSwapchain = XR_NULL_HANDLE;
	std::vector<VkImage> debugImages;
	int debugWidth = 0, debugHeight = 0;
	int debugContentWidth = 0, debugContentHeight = 0;
	VkBuffer debugStaging = VK_NULL_HANDLE;
	VkDeviceMemory debugStagingMemory = VK_NULL_HANDLE;
	void *debugStagingMapped = nullptr;
	VkCommandBuffer debugCommand = VK_NULL_HANDLE;
	VkFence debugFence = VK_NULL_HANDLE;
	bool debugSubmissionPending = false;
	bool debugVisible = false;
	XrTime lastCompactDebugUploadTime = 0;
	XrSwapchain swapchain = XR_NULL_HANDLE;
	int64_t swapchainFormat = 0;
	uint32_t renderWidth = 0;
	uint32_t renderHeight = 0;
	int renderScaleRequestedPercent = 100;
	int renderScaleSelectedPresetPercent = 100;
	float renderScaleEffectivePercent = 100.0f;
	uint32_t renderScaleRecommendedWidth = 0;
	uint32_t renderScaleRecommendedHeight = 0;
	uint32_t renderScaleRuntimeMaxWidth = 0;
	uint32_t renderScaleRuntimeMaxHeight = 0;
	int renderScaleFallbackReason = RENDER_SCALE_FALLBACK_NONE;
	int previousRenderScaleFallbackRequestedPercent = 0;
	int previousRenderScaleFallbackPercent = 0;
	int previousRenderScaleFallbackReason = RENDER_SCALE_FALLBACK_NONE;

	VkInstance vkInstance = VK_NULL_HANDLE;
	VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
	VkDevice device = VK_NULL_HANDLE;
	bool fragmentStoresAndAtomicsEnabled = false;
	uint32_t queueFamily = 0;
	VkQueue queue = VK_NULL_HANDLE;

	VkCommandPool commandPool = VK_NULL_HANDLE;
	VkRenderPass renderPass = VK_NULL_HANDLE;
	VkPipelineLayout pipelineLayout = VK_NULL_HANDLE;
	VkPipeline pipeline = VK_NULL_HANDLE;
	VkDescriptorSetLayout descriptorSetLayout = VK_NULL_HANDLE;
	VkDescriptorPool descriptorPool = VK_NULL_HANDLE;

	VkImage depthImage = VK_NULL_HANDLE;
	VkDeviceMemory depthMemory = VK_NULL_HANDLE;
	VkImageView depthView = VK_NULL_HANDLE;
	VkFormat depthFormat = VK_FORMAT_D24_UNORM_S8_UINT;

	VkBuffer vertexBuffer = VK_NULL_HANDLE;
	VkDeviceMemory vertexMemory = VK_NULL_HANDLE;
	VkBuffer indexBuffer = VK_NULL_HANDLE;
	VkDeviceMemory indexMemory = VK_NULL_HANDLE;

	std::vector<SwapchainImage> images;

	XrTime predictedDisplayTime = 0;
	long long lastPredictedDisplayTimeNs = 0;
	bool hasRefreshRateExt = false;
	PFN_xrEnumerateDisplayRefreshRatesFB enumerateRefreshRates = nullptr;
	PFN_xrGetDisplayRefreshRateFB getRefreshRate = nullptr;
	PFN_xrRequestDisplayRefreshRateFB requestRefreshRate = nullptr;
	bool refreshRateRequestAttempted = false;
	// Keep application layers hidden while the headset panel changes refresh
	// rate. Quest otherwise presents several menu frames at the old frequency.
	bool refreshRateReadyForFrames = false;
	int refreshRateRetryCount = 0;
	XrTime nextRefreshRateRetryTime = 0;
	float currentRefreshRateHz = kTargetDisplayRefreshRateHz;
	// Runtime-configurable target (vr_settings "RefreshRate"); the constant
	// above remains the safe default.
	float targetRefreshRateHz = kTargetDisplayRefreshRateHz;
	float elapsed = 0.0f;

	// XR_EXT_performance_settings supplies hints rather than hard clock locks.
	// Keep the requested menu value separate from the effective hint because
	// the extension deliberately has no API for clearing a hint in-place.
	bool hasPerformanceSettingsExt = false;
	PFN_xrPerfSettingsSetPerformanceLevelEXT setPerformanceLevel = nullptr;
	int requestedPerformanceMode = PERFORMANCE_MODE_SUSTAINED_HIGH;
	int activePerformanceMode = -1;
	// The headset-validated 125% profile holds 72 Hz with sustained CPU/GPU
	// hints. Keep both domains on the thermally sustainable public OpenXR level;
	// Boost remains an explicit short test rather than a shipping default.
	int requestedGpuPerformanceMode = PERFORMANCE_MODE_SUSTAINED_HIGH;
	int activeGpuPerformanceMode = -1;
	bool gpuPerformanceHintSucceededThisSession = false;
	bool cpuPerformanceHintSucceededThisSession = false;
	bool cpuBoostActive = false;
	bool boostThermallyBlocked = false;
	int boostReturnMode = PERFORMANCE_MODE_AUTO;
	XrTime boostExpiryDisplayTime = 0;
	long long boostExpiryMonotonicNs = 0;
	bool performanceAutoLogged = false;

	// This port runs game logic and rendering on the same dedicated thread.
	// XR_KHR_android_thread_settings lets the runtime identify that time-critical
	// CPU thread without the application forcing a Linux scheduling policy.
	bool hasAndroidThreadSettingsExt = false;
	PFN_xrSetAndroidApplicationThreadKHR setAndroidApplicationThread = nullptr;
	uint32_t applicationMainThreadId = 0;
	bool applicationMainThreadRegistered = false;

	FrameRenderer frameRenderer = nullptr;
	bool headPoseTrackedForFrame = false;
	bool theaterMode = true;
	bool theaterAnchorValid = false;
	XrSpace theaterSpace = XR_NULL_HANDLE;
	XrPosef theaterPose = {};

	// XR_META_performance_metrics is the authoritative Quest-side app timing
	// source. Vulkan timestamps remain useful because they isolate this
	// backend's command buffer and validate the runtime GPU number.
	bool hasPerformanceMetricsExt = false;
	bool performanceMetricsEnabled = false;
	PFN_xrEnumeratePerformanceMetricsCounterPathsMETA
		enumeratePerformanceCounterPaths = nullptr;
	PFN_xrSetPerformanceMetricsStateMETA
		setPerformanceMetricsState = nullptr;
	PFN_xrQueryPerformanceMetricsCounterMETA
		queryPerformanceCounter = nullptr;
	XrPath appCpuFrameTimePath = XR_NULL_PATH;
	XrPath appGpuFrameTimePath = XR_NULL_PATH;
	float appCpuFrameTimeMs = 0.0f;
	float appGpuFrameTimeMs = 0.0f;
	bool appCpuFrameTimeValid = false;
	bool appGpuFrameTimeValid = false;

	// Input
	XrActionSet actionSet = XR_NULL_HANDLE;
	XrPath handPath[2] = { XR_NULL_PATH, XR_NULL_PATH };
	XrAction gripPoseAction = XR_NULL_HANDLE;
	XrAction aimPoseAction = XR_NULL_HANDLE;
	XrSpace gripSpace[2] = { XR_NULL_HANDLE, XR_NULL_HANDLE };
	XrSpace aimSpace[2] = { XR_NULL_HANDLE, XR_NULL_HANDLE };
	XrAction thumbstickAction = XR_NULL_HANDLE;
	XrAction hapticAction = XR_NULL_HANDLE;
	XrAction triggerAction = XR_NULL_HANDLE;
	XrAction squeezeAction = XR_NULL_HANDLE;
	XrAction thumbClickAction = XR_NULL_HANDLE;
	XrAction aAction = XR_NULL_HANDLE;
	XrAction bAction = XR_NULL_HANDLE;
	XrAction xAction = XR_NULL_HANDLE;
	XrAction yAction = XR_NULL_HANDLE;
	XrAction menuAction = XR_NULL_HANDLE;
	ControllerInput input = {};
};

State g;

// ---------------------------------------------------------------------------
// Vulkan helpers
// ---------------------------------------------------------------------------

bool
findMemoryType(uint32_t typeBits, VkMemoryPropertyFlags properties, uint32_t *out)
{
	VkPhysicalDeviceMemoryProperties memProps;
	vkGetPhysicalDeviceMemoryProperties(g.physicalDevice, &memProps);
	for(uint32_t i = 0; i < memProps.memoryTypeCount; i++){
		if((typeBits & (1u << i)) == 0)
			continue;
		if((memProps.memoryTypes[i].propertyFlags & properties) == properties){
			*out = i;
			return true;
		}
	}
	LOGE("no Vulkan memory type for bits %u properties %u", typeBits, properties);
	return false;
}

bool
createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
             VkMemoryPropertyFlags properties, VkBuffer *bufferOut,
             VkDeviceMemory *memoryOut)
{
	VkBufferCreateInfo bufferInfo = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
	bufferInfo.size = size;
	bufferInfo.usage = usage;
	bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	VK_CHECK(vkCreateBuffer(g.device, &bufferInfo, nullptr, bufferOut), "vkCreateBuffer");

	VkMemoryRequirements requirements;
	vkGetBufferMemoryRequirements(g.device, *bufferOut, &requirements);

	uint32_t typeIndex = 0;
	if(!findMemoryType(requirements.memoryTypeBits, properties, &typeIndex))
		return false;

	VkMemoryAllocateInfo allocInfo = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO };
	allocInfo.allocationSize = requirements.size;
	allocInfo.memoryTypeIndex = typeIndex;
	VK_CHECK(vkAllocateMemory(g.device, &allocInfo, nullptr, memoryOut), "vkAllocateMemory");
	VK_CHECK(vkBindBufferMemory(g.device, *bufferOut, *memoryOut, 0), "vkBindBufferMemory");
	return true;
}

bool
uploadThroughHostBuffer(const void *data, VkDeviceSize size,
                        VkBufferUsageFlags usage, VkBuffer *bufferOut,
                        VkDeviceMemory *memoryOut)
{
	// The bring-up geometry is a few kilobytes and is written once. A
	// host-visible buffer avoids a staging copy and a transfer submission
	// before the device is even known to work.
	if(!createBuffer(size, usage,
	                 VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
	                 bufferOut, memoryOut))
		return false;
	void *mapped = nullptr;
	VK_CHECK(vkMapMemory(g.device, *memoryOut, 0, size, 0, &mapped), "vkMapMemory");
	memcpy(mapped, data, (size_t)size);
	vkUnmapMemory(g.device, *memoryOut);
	return true;
}

VkShaderModule
createShaderModule(const uint32_t *code, size_t byteSize)
{
	VkShaderModuleCreateInfo info = { VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO };
	info.codeSize = byteSize;
	info.pCode = code;
	VkShaderModule module = VK_NULL_HANDLE;
	if(vkCreateShaderModule(g.device, &info, nullptr, &module) != VK_SUCCESS){
		LOGE("vkCreateShaderModule failed");
		return VK_NULL_HANDLE;
	}
	return module;
}

// ---------------------------------------------------------------------------
// OpenXR setup
// ---------------------------------------------------------------------------

bool
initialiseLoader(android_app *app)
{
	PFN_xrInitializeLoaderKHR xrInitializeLoaderKHR = nullptr;
	XrResult result = xrGetInstanceProcAddr(
		XR_NULL_HANDLE, "xrInitializeLoaderKHR",
		(PFN_xrVoidFunction *)&xrInitializeLoaderKHR);
	if(XR_FAILED(result) || xrInitializeLoaderKHR == nullptr){
		LOGE("xrInitializeLoaderKHR unavailable: %d", (int)result);
		return false;
	}

	XrLoaderInitInfoAndroidKHR loaderInfo = { XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR };
	loaderInfo.applicationVM = app->activity->vm;
	loaderInfo.applicationContext = app->activity->clazz;
	XR_CHECK(xrInitializeLoaderKHR((const XrLoaderInitInfoBaseHeaderKHR *)&loaderInfo),
	         "xrInitializeLoaderKHR");
	return true;
}

bool
applyAndroidThreadSettings(const char *reason)
{
	if(!g.hasAndroidThreadSettingsExt ||
	   g.setAndroidApplicationThread == nullptr ||
	   g.session == XR_NULL_HANDLE || g.applicationMainThreadId == 0)
		return false;

	const XrResult result = g.setAndroidApplicationThread(
		g.session, XR_ANDROID_THREAD_TYPE_APPLICATION_MAIN_KHR,
		g.applicationMainThreadId);
	g.applicationMainThreadRegistered = XR_SUCCEEDED(result);
	if(g.applicationMainThreadRegistered)
		LOGI("XR_KHR_android_thread_settings application-main tid=%u (%s): result=%d",
		     g.applicationMainThreadId, reason, (int)result);
	else
		LOGW("xrSetAndroidApplicationThreadKHR application-main tid=%u (%s) failed: %d",
		     g.applicationMainThreadId, reason, (int)result);
	return g.applicationMainThreadRegistered;
}

bool
createInstance(android_app *app)
{
	uint32_t extensionCount = 0;
	xrEnumerateInstanceExtensionProperties(nullptr, 0, &extensionCount, nullptr);
	std::vector<XrExtensionProperties> available(
		extensionCount, { XR_TYPE_EXTENSION_PROPERTIES });
	xrEnumerateInstanceExtensionProperties(nullptr, extensionCount,
	                                       &extensionCount, available.data());

	auto has = [&](const char *name){
		for(const XrExtensionProperties &e : available)
			if(strcmp(e.extensionName, name) == 0)
				return true;
		return false;
	};

	std::vector<const char *> enabled;
	if(!has(XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME)){
		LOGE("runtime does not expose %s", XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME);
		return false;
	}
	enabled.push_back(XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME);
	if(has(XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME))
		enabled.push_back(XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME);
	// Standalone Quest applications choose their own display frequency. The
	// Quest Link setting on the PC does not apply to this native process.
	g.hasRefreshRateExt = has(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
	if(g.hasRefreshRateExt)
		enabled.push_back(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
	g.hasPerformanceMetricsExt =
		has(XR_META_PERFORMANCE_METRICS_EXTENSION_NAME);
	if(g.hasPerformanceMetricsExt)
		enabled.push_back(XR_META_PERFORMANCE_METRICS_EXTENSION_NAME);
	g.hasPerformanceSettingsExt =
		has(XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME);
	if(g.hasPerformanceSettingsExt)
		enabled.push_back(XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME);
	g.hasAndroidThreadSettingsExt =
		has(XR_KHR_ANDROID_THREAD_SETTINGS_EXTENSION_NAME);
	if(g.hasAndroidThreadSettingsExt)
		enabled.push_back(XR_KHR_ANDROID_THREAD_SETTINGS_EXTENSION_NAME);
	XrInstanceCreateInfoAndroidKHR androidInfo = { XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR };
	androidInfo.applicationVM = app->activity->vm;
	androidInfo.applicationActivity = app->activity->clazz;

	XrInstanceCreateInfo info = { XR_TYPE_INSTANCE_CREATE_INFO };
	info.next = &androidInfo;
	info.enabledExtensionCount = (uint32_t)enabled.size();
	info.enabledExtensionNames = enabled.data();
	strcpy(info.applicationInfo.applicationName, "Vice City VR");
	info.applicationInfo.applicationVersion = 1;
	strcpy(info.applicationInfo.engineName, "reVC");
	info.applicationInfo.engineVersion = 1;
	info.applicationInfo.apiVersion = XR_API_VERSION_1_0;

	XR_CHECK(xrCreateInstance(&info, &g.instance), "xrCreateInstance");
	if(g.hasRefreshRateExt){
		const XrResult enumerateResult = xrGetInstanceProcAddr(
			g.instance, "xrEnumerateDisplayRefreshRatesFB",
			(PFN_xrVoidFunction *)&g.enumerateRefreshRates);
		const XrResult getResult = xrGetInstanceProcAddr(
			g.instance, "xrGetDisplayRefreshRateFB",
			(PFN_xrVoidFunction *)&g.getRefreshRate);
		const XrResult requestResult = xrGetInstanceProcAddr(
			g.instance, "xrRequestDisplayRefreshRateFB",
			(PFN_xrVoidFunction *)&g.requestRefreshRate);
		if(XR_FAILED(enumerateResult) || XR_FAILED(getResult) ||
		   XR_FAILED(requestResult) || g.enumerateRefreshRates == nullptr ||
		   g.getRefreshRate == nullptr || g.requestRefreshRate == nullptr){
			LOGE("XR_FB_display_refresh_rate functions unavailable: %d/%d/%d",
			     (int)enumerateResult, (int)getResult, (int)requestResult);
			g.hasRefreshRateExt = false;
		}
	}
	g.refreshRateReadyForFrames = !g.hasRefreshRateExt;
	if(g.hasPerformanceSettingsExt){
		const XrResult result = xrGetInstanceProcAddr(
			g.instance, "xrPerfSettingsSetPerformanceLevelEXT",
			(PFN_xrVoidFunction *)&g.setPerformanceLevel);
		if(XR_FAILED(result) || g.setPerformanceLevel == nullptr){
			LOGE("XR_EXT_performance_settings entry point unavailable: %d",
			     (int)result);
			g.hasPerformanceSettingsExt = false;
			g.setPerformanceLevel = nullptr;
		}else
			LOGI("XR_EXT_performance_settings supported");
	}else
		LOGI("XR_EXT_performance_settings not supported; runtime controls clocks");
	if(g.hasAndroidThreadSettingsExt){
		const XrResult result = xrGetInstanceProcAddr(
			g.instance, "xrSetAndroidApplicationThreadKHR",
			(PFN_xrVoidFunction *)&g.setAndroidApplicationThread);
		if(XR_FAILED(result) || g.setAndroidApplicationThread == nullptr){
			LOGW("XR_KHR_android_thread_settings entry point unavailable: %d",
			     (int)result);
			g.hasAndroidThreadSettingsExt = false;
			g.setAndroidApplicationThread = nullptr;
		}else
			LOGI("XR_KHR_android_thread_settings supported");
	}else
		LOGI("XR_KHR_android_thread_settings not supported");
	if(g.hasPerformanceMetricsExt){
		const XrResult enumerateResult = xrGetInstanceProcAddr(
			g.instance,
			"xrEnumeratePerformanceMetricsCounterPathsMETA",
			(PFN_xrVoidFunction *)&g.enumeratePerformanceCounterPaths);
		const XrResult setResult = xrGetInstanceProcAddr(
			g.instance, "xrSetPerformanceMetricsStateMETA",
			(PFN_xrVoidFunction *)&g.setPerformanceMetricsState);
		const XrResult queryResult = xrGetInstanceProcAddr(
			g.instance, "xrQueryPerformanceMetricsCounterMETA",
			(PFN_xrVoidFunction *)&g.queryPerformanceCounter);
		if(XR_FAILED(enumerateResult) || XR_FAILED(setResult) ||
		   XR_FAILED(queryResult) ||
		   g.enumeratePerformanceCounterPaths == nullptr ||
		   g.setPerformanceMetricsState == nullptr ||
		   g.queryPerformanceCounter == nullptr){
			LOGE("XR_META_performance_metrics functions unavailable: "
			     "%d/%d/%d", (int)enumerateResult, (int)setResult,
			     (int)queryResult);
			g.hasPerformanceMetricsExt = false;
		}else{
			uint32_t count = 0;
			if(XR_SUCCEEDED(g.enumeratePerformanceCounterPaths(
				g.instance, 0, &count, nullptr)) && count > 0){
				std::vector<XrPath> paths(count);
				if(XR_SUCCEEDED(g.enumeratePerformanceCounterPaths(
					g.instance, count, &count, paths.data()))){
					XrPath cpuCandidate = XR_NULL_PATH;
					XrPath gpuCandidate = XR_NULL_PATH;
					xrStringToPath(g.instance,
						"/perfmetrics_meta/app/cpu_frametime",
						&cpuCandidate);
					xrStringToPath(g.instance,
						"/perfmetrics_meta/app/gpu_frametime",
						&gpuCandidate);
					for(XrPath path : paths){
						if(path == cpuCandidate)
							g.appCpuFrameTimePath = path;
						if(path == gpuCandidate)
							g.appGpuFrameTimePath = path;
					}
				}
			}
			LOGI("XR_META performance metrics: CPU=%s GPU=%s",
			     g.appCpuFrameTimePath != XR_NULL_PATH ?
			     	"available" : "missing",
			     g.appGpuFrameTimePath != XR_NULL_PATH ?
			     	"available" : "missing");
		}
	}

	XrInstanceProperties properties = { XR_TYPE_INSTANCE_PROPERTIES };
	if(XR_SUCCEEDED(xrGetInstanceProperties(g.instance, &properties)))
		LOGI("OpenXR runtime: %s", properties.runtimeName);
	return true;
}

bool
createVulkan(void)
{
	XrSystemGetInfo systemInfo = { XR_TYPE_SYSTEM_GET_INFO };
	systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
	XR_CHECK(xrGetSystem(g.instance, &systemInfo, &g.systemId), "xrGetSystem");

	PFN_xrGetVulkanGraphicsRequirements2KHR getRequirements = nullptr;
	PFN_xrCreateVulkanInstanceKHR createVulkanInstance = nullptr;
	PFN_xrGetVulkanGraphicsDevice2KHR getGraphicsDevice = nullptr;
	PFN_xrCreateVulkanDeviceKHR createVulkanDevice = nullptr;
	xrGetInstanceProcAddr(g.instance, "xrGetVulkanGraphicsRequirements2KHR",
	                      (PFN_xrVoidFunction *)&getRequirements);
	xrGetInstanceProcAddr(g.instance, "xrCreateVulkanInstanceKHR",
	                      (PFN_xrVoidFunction *)&createVulkanInstance);
	xrGetInstanceProcAddr(g.instance, "xrGetVulkanGraphicsDevice2KHR",
	                      (PFN_xrVoidFunction *)&getGraphicsDevice);
	xrGetInstanceProcAddr(g.instance, "xrCreateVulkanDeviceKHR",
	                      (PFN_xrVoidFunction *)&createVulkanDevice);
	if(getRequirements == nullptr || createVulkanInstance == nullptr ||
	   getGraphicsDevice == nullptr || createVulkanDevice == nullptr){
		LOGE("XR_KHR_vulkan_enable2 entry points missing");
		return false;
	}

	XrGraphicsRequirementsVulkan2KHR requirements = {
		XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN2_KHR };
	XR_CHECK(getRequirements(g.instance, g.systemId, &requirements),
	         "xrGetVulkanGraphicsRequirements2KHR");

	// The runtime creates the VkInstance on our behalf so it can inject the
	// extensions it needs for swapchain sharing.
	VkApplicationInfo appInfo = { VK_STRUCTURE_TYPE_APPLICATION_INFO };
	appInfo.pApplicationName = "Vice City VR";
	appInfo.applicationVersion = 1;
	appInfo.pEngineName = "reVC";
	appInfo.engineVersion = 1;
	appInfo.apiVersion = VK_API_VERSION_1_1;

	VkInstanceCreateInfo vkInstanceInfo = { VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO };
	vkInstanceInfo.pApplicationInfo = &appInfo;

	XrVulkanInstanceCreateInfoKHR xrVkInstanceInfo = {
		XR_TYPE_VULKAN_INSTANCE_CREATE_INFO_KHR };
	xrVkInstanceInfo.systemId = g.systemId;
	xrVkInstanceInfo.pfnGetInstanceProcAddr = &vkGetInstanceProcAddr;
	xrVkInstanceInfo.vulkanCreateInfo = &vkInstanceInfo;

	VkResult vkResult = VK_SUCCESS;
	XR_CHECK(createVulkanInstance(g.instance, &xrVkInstanceInfo, &g.vkInstance, &vkResult),
	         "xrCreateVulkanInstanceKHR");
	VK_CHECK(vkResult, "vkCreateInstance (via OpenXR)");

	XrVulkanGraphicsDeviceGetInfoKHR deviceGetInfo = {
		XR_TYPE_VULKAN_GRAPHICS_DEVICE_GET_INFO_KHR };
	deviceGetInfo.systemId = g.systemId;
	deviceGetInfo.vulkanInstance = g.vkInstance;
	XR_CHECK(getGraphicsDevice(g.instance, &deviceGetInfo, &g.physicalDevice),
	         "xrGetVulkanGraphicsDevice2KHR");

	VkPhysicalDeviceProperties physicalProperties;
	vkGetPhysicalDeviceProperties(g.physicalDevice, &physicalProperties);
	LOGI("Vulkan device: %s (API %u.%u.%u)", physicalProperties.deviceName,
	     VK_VERSION_MAJOR(physicalProperties.apiVersion),
	     VK_VERSION_MINOR(physicalProperties.apiVersion),
	     VK_VERSION_PATCH(physicalProperties.apiVersion));

	uint32_t familyCount = 0;
	vkGetPhysicalDeviceQueueFamilyProperties(g.physicalDevice, &familyCount, nullptr);
	std::vector<VkQueueFamilyProperties> families(familyCount);
	vkGetPhysicalDeviceQueueFamilyProperties(g.physicalDevice, &familyCount, families.data());
	bool foundFamily = false;
	for(uint32_t i = 0; i < familyCount; i++)
		if(families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT){
			g.queueFamily = i;
			foundFamily = true;
			break;
		}
	if(!foundFamily){
		LOGE("no graphics queue family");
		return false;
	}

	const float priority = 1.0f;
	VkDeviceQueueCreateInfo queueInfo = { VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO };
	queueInfo.queueFamilyIndex = g.queueFamily;
	queueInfo.queueCount = 1;
	queueInfo.pQueuePriorities = &priority;

	// Multiview is the load-bearing feature of this backend, so it is requested
	// explicitly rather than relying on it being enabled by default.
	VkPhysicalDeviceMultiviewFeatures multiviewFeatures = {
		VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MULTIVIEW_FEATURES };
	multiviewFeatures.multiview = VK_TRUE;

	VkPhysicalDeviceFeatures deviceFeatures = {};
	VkPhysicalDeviceFeatures availableFeatures = {};
	vkGetPhysicalDeviceFeatures(g.physicalDevice, &availableFeatures);
	deviceFeatures.fragmentStoresAndAtomics =
		availableFeatures.fragmentStoresAndAtomics;
	g.fragmentStoresAndAtomicsEnabled =
		deviceFeatures.fragmentStoresAndAtomics != VK_FALSE;
	deviceFeatures.samplerAnisotropy = VK_TRUE;
	deviceFeatures.textureCompressionASTC_LDR = VK_TRUE;

	VkDeviceCreateInfo deviceInfo = { VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO };
	deviceInfo.pNext = &multiviewFeatures;
	deviceInfo.queueCreateInfoCount = 1;
	deviceInfo.pQueueCreateInfos = &queueInfo;
	deviceInfo.pEnabledFeatures = &deviceFeatures;

	XrVulkanDeviceCreateInfoKHR xrDeviceInfo = { XR_TYPE_VULKAN_DEVICE_CREATE_INFO_KHR };
	xrDeviceInfo.systemId = g.systemId;
	xrDeviceInfo.pfnGetInstanceProcAddr = &vkGetInstanceProcAddr;
	xrDeviceInfo.vulkanPhysicalDevice = g.physicalDevice;
	xrDeviceInfo.vulkanCreateInfo = &deviceInfo;

	XR_CHECK(createVulkanDevice(g.instance, &xrDeviceInfo, &g.device, &vkResult),
	         "xrCreateVulkanDeviceKHR");
	VK_CHECK(vkResult, "vkCreateDevice (via OpenXR)");

	vkGetDeviceQueue(g.device, g.queueFamily, 0, &g.queue);
	return true;
}

bool
createSession(void)
{
	XrGraphicsBindingVulkan2KHR binding = { XR_TYPE_GRAPHICS_BINDING_VULKAN2_KHR };
	binding.instance = g.vkInstance;
	binding.physicalDevice = g.physicalDevice;
	binding.device = g.device;
	binding.queueFamilyIndex = g.queueFamily;
	binding.queueIndex = 0;

	XrSessionCreateInfo info = { XR_TYPE_SESSION_CREATE_INFO };
	info.next = &binding;
	info.systemId = g.systemId;
	XR_CHECK(xrCreateSession(g.instance, &info, &g.session), "xrCreateSession");
	// The specification only requires a valid session. Register immediately so
	// the runtime knows which CPU thread is critical while game resources are
	// initialised, then reassert at READY/FOCUSED for runtimes which reset
	// scheduling attributes across lifecycle transitions.
	applyAndroidThreadSettings("session created");
	// Thermal blocks and effective hints belong to one OpenXR session. A new
	// session starts from runtime policy again while retaining the requested
	// menu mode so READY can apply it.
	g.activePerformanceMode = -1;
	g.activeGpuPerformanceMode = -1;
	g.cpuPerformanceHintSucceededThisSession = false;
	g.gpuPerformanceHintSucceededThisSession = false;
	g.cpuBoostActive = false;
	g.boostThermallyBlocked = false;
	g.boostExpiryDisplayTime = 0;
	g.boostExpiryMonotonicNs = 0;
	g.performanceAutoLogged = false;

	// STAGE gives a floor-relative origin, which is what a standing game wants.
	// Not every runtime configuration offers it, so LOCAL remains the fallback.
	uint32_t spaceCount = 0;
	xrEnumerateReferenceSpaces(g.session, 0, &spaceCount, nullptr);
	std::vector<XrReferenceSpaceType> spaces(spaceCount);
	xrEnumerateReferenceSpaces(g.session, spaceCount, &spaceCount, spaces.data());
	XrReferenceSpaceType chosen = XR_REFERENCE_SPACE_TYPE_LOCAL;
	for(XrReferenceSpaceType type : spaces)
		if(type == XR_REFERENCE_SPACE_TYPE_STAGE){
			chosen = XR_REFERENCE_SPACE_TYPE_STAGE;
			break;
		}

	XrReferenceSpaceCreateInfo spaceInfo = { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
	spaceInfo.referenceSpaceType = chosen;
	spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;
	XR_CHECK(xrCreateReferenceSpace(g.session, &spaceInfo, &g.space),
	         "xrCreateReferenceSpace");

	// Always create LOCAL as well. If STAGE turns out not to be tracking --
	// which happens without a configured play area -- locating views in it
	// yields no valid position, and rendering would be skipped entirely.
	XrReferenceSpaceCreateInfo localInfo = { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
	localInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
	localInfo.poseInReferenceSpace.orientation.w = 1.0f;
	if(XR_FAILED(xrCreateReferenceSpace(g.session, &localInfo, &g.localSpace)))
		g.localSpace = XR_NULL_HANDLE;

	// VIEW space carries the head-locked quad layers (the desktop's debug
	// overlay and VR menu attach to gViewSpace the same way).
	XrReferenceSpaceCreateInfo viewInfo = { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
	viewInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
	viewInfo.poseInReferenceSpace.orientation.w = 1.0f;
	if(XR_FAILED(xrCreateReferenceSpace(g.session, &viewInfo, &g.viewSpace)))
		g.viewSpace = XR_NULL_HANDLE;

	LOGI("reference space: %s (local fallback %s)",
	     chosen == XR_REFERENCE_SPACE_TYPE_STAGE ? "STAGE" : "LOCAL",
	     g.localSpace != XR_NULL_HANDLE ? "available" : "unavailable");
	return true;
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

XrAction
makeAction(const char *name, const char *localised, XrActionType type,
           bool perHand)
{
	XrActionCreateInfo info = { XR_TYPE_ACTION_CREATE_INFO };
	info.actionType = type;
	strcpy(info.actionName, name);
	strcpy(info.localizedActionName, localised);
	if(perHand){
		info.countSubactionPaths = 2;
		info.subactionPaths = g.handPath;
	}
	XrAction action = XR_NULL_HANDLE;
	if(XR_FAILED(xrCreateAction(g.actionSet, &info, &action)))
		LOGE("xrCreateAction failed for %s", name);
	return action;
}

bool
createActions(void)
{
	XrActionSetCreateInfo setInfo = { XR_TYPE_ACTION_SET_CREATE_INFO };
	strcpy(setInfo.actionSetName, "gameplay");
	strcpy(setInfo.localizedActionSetName, "Gameplay");
	XR_CHECK(xrCreateActionSet(g.instance, &setInfo, &g.actionSet),
	         "xrCreateActionSet");

	xrStringToPath(g.instance, "/user/hand/left", &g.handPath[0]);
	xrStringToPath(g.instance, "/user/hand/right", &g.handPath[1]);

	g.thumbstickAction = makeAction("thumbstick", "Thumbstick",
	                                XR_ACTION_TYPE_VECTOR2F_INPUT, true);
	g.gripPoseAction = makeAction("grippose", "Grip Pose",
	                              XR_ACTION_TYPE_POSE_INPUT, true);
	g.aimPoseAction = makeAction("aimpose", "Aim Pose",
	                             XR_ACTION_TYPE_POSE_INPUT, true);
	g.triggerAction = makeAction("trigger", "Trigger",
	                             XR_ACTION_TYPE_FLOAT_INPUT, true);
	g.squeezeAction = makeAction("squeeze", "Grip",
	                             XR_ACTION_TYPE_FLOAT_INPUT, true);
	g.thumbClickAction = makeAction("thumbclick", "Thumbstick Click",
	                                XR_ACTION_TYPE_BOOLEAN_INPUT, true);
	g.aAction = makeAction("abutton", "A", XR_ACTION_TYPE_BOOLEAN_INPUT, false);
	g.bAction = makeAction("bbutton", "B", XR_ACTION_TYPE_BOOLEAN_INPUT, false);
	g.xAction = makeAction("xbutton", "X", XR_ACTION_TYPE_BOOLEAN_INPUT, false);
	g.yAction = makeAction("ybutton", "Y", XR_ACTION_TYPE_BOOLEAN_INPUT, false);
	g.menuAction = makeAction("menu", "Menu", XR_ACTION_TYPE_BOOLEAN_INPUT, false);
	g.hapticAction = makeAction("haptic", "Haptic",
	                            XR_ACTION_TYPE_VIBRATION_OUTPUT, true);

	struct Binding { XrAction action; const char *path; };
	const Binding bindings[] = {
		{ g.gripPoseAction,   "/user/hand/left/input/grip/pose" },
		{ g.gripPoseAction,   "/user/hand/right/input/grip/pose" },
		{ g.aimPoseAction,    "/user/hand/left/input/aim/pose" },
		{ g.aimPoseAction,    "/user/hand/right/input/aim/pose" },
		{ g.hapticAction,     "/user/hand/left/output/haptic" },
		{ g.hapticAction,     "/user/hand/right/output/haptic" },
		{ g.thumbstickAction, "/user/hand/left/input/thumbstick" },
		{ g.thumbstickAction, "/user/hand/right/input/thumbstick" },
		{ g.triggerAction,    "/user/hand/left/input/trigger/value" },
		{ g.triggerAction,    "/user/hand/right/input/trigger/value" },
		{ g.squeezeAction,    "/user/hand/left/input/squeeze/value" },
		{ g.squeezeAction,    "/user/hand/right/input/squeeze/value" },
		{ g.thumbClickAction, "/user/hand/left/input/thumbstick/click" },
		{ g.thumbClickAction, "/user/hand/right/input/thumbstick/click" },
		{ g.aAction,          "/user/hand/right/input/a/click" },
		{ g.bAction,          "/user/hand/right/input/b/click" },
		{ g.xAction,          "/user/hand/left/input/x/click" },
		{ g.yAction,          "/user/hand/left/input/y/click" },
		// Only the left controller exposes a menu button; the right one's
		// system button belongs to the runtime.
		{ g.menuAction,       "/user/hand/left/input/menu/click" },
	};

	std::vector<XrActionSuggestedBinding> suggested;
	for(const Binding &binding : bindings){
		XrPath path = XR_NULL_PATH;
		if(XR_FAILED(xrStringToPath(g.instance, binding.path, &path)))
			continue;
		suggested.push_back({ binding.action, path });
	}

	XrPath profile = XR_NULL_PATH;
	xrStringToPath(g.instance, "/interaction_profiles/oculus/touch_controller",
	               &profile);
	XrInteractionProfileSuggestedBinding suggestion = {
		XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING };
	suggestion.interactionProfile = profile;
	suggestion.countSuggestedBindings = (uint32_t)suggested.size();
	suggestion.suggestedBindings = suggested.data();
	XR_CHECK(xrSuggestInteractionProfileBindings(g.instance, &suggestion),
	         "xrSuggestInteractionProfileBindings");

	XrSessionActionSetsAttachInfo attachInfo = {
		XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO };
	attachInfo.countActionSets = 1;
	attachInfo.actionSets = &g.actionSet;
	XR_CHECK(xrAttachSessionActionSets(g.session, &attachInfo),
	         "xrAttachSessionActionSets");

	for(int hand = 0; hand < 2; hand++){
		XrActionSpaceCreateInfo spaceInfo = {
			XR_TYPE_ACTION_SPACE_CREATE_INFO };
		spaceInfo.subactionPath = g.handPath[hand];
		spaceInfo.poseInActionSpace.orientation.w = 1.0f;

		spaceInfo.action = g.gripPoseAction;
		XR_CHECK(xrCreateActionSpace(g.session, &spaceInfo,
		                            &g.gripSpace[hand]),
		         "xrCreateActionSpace(grip)");
		spaceInfo.action = g.aimPoseAction;
		XR_CHECK(xrCreateActionSpace(g.session, &spaceInfo,
		                            &g.aimSpace[hand]),
		         "xrCreateActionSpace(aim)");
	}

	LOGI("input: %zu bindings attached", suggested.size());
	return true;
}

float
readFloat(XrAction action, int hand)
{
	XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
	info.action = action;
	info.subactionPath = g.handPath[hand];
	XrActionStateFloat state = { XR_TYPE_ACTION_STATE_FLOAT };
	if(XR_FAILED(xrGetActionStateFloat(g.session, &info, &state)) || !state.isActive)
		return 0.0f;
	return state.currentState;
}

bool
readBool(XrAction action, int hand)
{
	XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
	info.action = action;
	info.subactionPath = hand >= 0 ? g.handPath[hand] : XR_NULL_PATH;
	XrActionStateBoolean state = { XR_TYPE_ACTION_STATE_BOOLEAN };
	if(XR_FAILED(xrGetActionStateBoolean(g.session, &info, &state)) || !state.isActive)
		return false;
	return state.currentState == XR_TRUE;
}

void
readStick(int hand, float *outX, float *outY)
{
	XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
	info.action = g.thumbstickAction;
	info.subactionPath = g.handPath[hand];
	XrActionStateVector2f state = { XR_TYPE_ACTION_STATE_VECTOR2F };
	if(XR_FAILED(xrGetActionStateVector2f(g.session, &info, &state)) || !state.isActive){
		*outX = *outY = 0.0f;
		return;
	}
	*outX = state.currentState.x;
	*outY = state.currentState.y;
}

void
syncInput(void)
{
	if(g.actionSet == XR_NULL_HANDLE || g.sessionState != XR_SESSION_STATE_FOCUSED)
		return;

	XrActiveActionSet active = { g.actionSet, XR_NULL_PATH };
	XrActionsSyncInfo syncInfo = { XR_TYPE_ACTIONS_SYNC_INFO };
	syncInfo.countActiveActionSets = 1;
	syncInfo.activeActionSets = &active;
	if(XR_FAILED(xrSyncActions(g.session, &syncInfo)))
		return;

	readStick(0, &g.input.leftStickX, &g.input.leftStickY);
	readStick(1, &g.input.rightStickX, &g.input.rightStickY);
	g.input.leftTrigger = readFloat(g.triggerAction, 0);
	g.input.rightTrigger = readFloat(g.triggerAction, 1);
	g.input.leftGrip = readFloat(g.squeezeAction, 0);
	g.input.rightGrip = readFloat(g.squeezeAction, 1);
	g.input.leftStickClick = readBool(g.thumbClickAction, 0);
	g.input.rightStickClick = readBool(g.thumbClickAction, 1);
	g.input.a = readBool(g.aAction, -1);
	g.input.b = readBool(g.bAction, -1);
	g.input.x = readBool(g.xAction, -1);
	g.input.y = readBool(g.yAction, -1);
	g.input.menu = readBool(g.menuAction, -1);
}

void
locateTrackedPose(XrSpace actionSpace, XrSpace baseSpace, XrTime time,
                  TrackedPose *out)
{
	out->valid = false;
	if(actionSpace == XR_NULL_HANDLE || baseSpace == XR_NULL_HANDLE)
		return;

	XrSpaceLocation location = { XR_TYPE_SPACE_LOCATION };
	if(XR_FAILED(xrLocateSpace(actionSpace, baseSpace, time, &location)))
		return;
	const XrSpaceLocationFlags required =
		XR_SPACE_LOCATION_POSITION_VALID_BIT |
		XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
	if((location.locationFlags & required) != required)
		return;

	out->position[0] = location.pose.position.x;
	out->position[1] = location.pose.position.y;
	out->position[2] = location.pose.position.z;
	out->orientation[0] = location.pose.orientation.x;
	out->orientation[1] = location.pose.orientation.y;
	out->orientation[2] = location.pose.orientation.z;
	out->orientation[3] = location.pose.orientation.w;
	out->valid = true;
}

bool
isPoseActionActive(XrAction action, int hand)
{
	if(action == XR_NULL_HANDLE || g.session == XR_NULL_HANDLE)
		return false;

	XrActionStateGetInfo getInfo = { XR_TYPE_ACTION_STATE_GET_INFO };
	getInfo.action = action;
	getInfo.subactionPath = g.handPath[hand];
	XrActionStatePose state = { XR_TYPE_ACTION_STATE_POSE };
	return XR_SUCCEEDED(xrGetActionStatePose(g.session, &getInfo, &state)) &&
	       state.isActive == XR_TRUE;
}

void
locateControllerPoses(XrSpace baseSpace, XrTime time)
{
	for(int hand = 0; hand < 2; hand++){
		if(isPoseActionActive(g.gripPoseAction, hand))
			locateTrackedPose(g.gripSpace[hand], baseSpace, time,
			                 &g.input.gripPose[hand]);
		else
			g.input.gripPose[hand].valid = false;

		if(isPoseActionActive(g.aimPoseAction, hand))
			locateTrackedPose(g.aimSpace[hand], baseSpace, time,
			                 &g.input.aimPose[hand]);
		else
			g.input.aimPose[hand].valid = false;
	}
}

bool
createSwapchain(void)
{
	uint32_t viewCount = 0;
	XR_CHECK(xrEnumerateViewConfigurationViews(
	             g.instance, g.systemId,
	             XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &viewCount, nullptr),
	         "xrEnumerateViewConfigurationViews");
	if(viewCount != 2){
		LOGE("expected a stereo view configuration, got %u views", viewCount);
		return false;
	}
	for(uint32_t i = 0; i < 2; i++)
		g.viewConfigs[i] = { XR_TYPE_VIEW_CONFIGURATION_VIEW };
	XR_CHECK(xrEnumerateViewConfigurationViews(
	             g.instance, g.systemId,
	             XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 2, &viewCount, g.viewConfigs),
	         "xrEnumerateViewConfigurationViews");

	char settingsPath[512];
	snprintf(settingsPath, sizeof(settingsPath), "%s/vr_settings.ini",
		platform::gameDataRoot());
	// Apply the tested Quest baseline once when upgrading an older settings
	// file. The version marker is written last, so a partial write retries on
	// the next launch. After migration every menu option remains user-editable.
	const int baselineVersion = (int)GetPrivateProfileIntA(
		"VR", "QuestBaselineProfileVersion", 0, settingsPath);
	if(baselineVersion < 1){
		struct BaselineSetting { const char *key; const char *value; };
		static const BaselineSetting settings[] = {
			{ "RenderScalePercent", "100" },
			{ "Sgsr2Mode", "0" },
			{ "CpuPerformanceMode", "1" },
			{ "GpuPerformanceMode", "1" },
			{ "OcclusionCulling", "1" },
			{ "OcclusionCullingModeV2", "2" },
			{ "PhysicsDirectorMode", "3" },
			{ "PhysicsDirectorPreset", "0" },
			{ "VehicleVisualBudgetMode", "0" },
			{ "ModelSet", "1" },
			{ "ModelSetWorld", "1" },
			{ "ModelSetVegetation", "0" },
			{ "ModelSetVehicles", "0" },
			{ "ModelSetPeds", "0" },
			{ "ModelSetWeapons", "1" }
		};
		bool migrated = true;
		for(size_t i = 0; i < sizeof(settings)/sizeof(settings[0]); i++)
			migrated = WritePrivateProfileStringA("VR", settings[i].key,
				settings[i].value, settingsPath) && migrated;
		if(migrated)
			migrated = WritePrivateProfileStringA("VR",
				"QuestBaselineProfileVersion", "1", settingsPath);
		LOGI("Quest baseline profile migration: version=%d result=%s path=%s",
		     baselineVersion, migrated ? "applied" : "FAILED", settingsPath);
	}
	// 0.5.4 moves the baseline down to native resolution. The old 125%
	// left nothing for the effects added since, and a settings file
	// written by an earlier build still carries it. Only the scale is
	// rewritten; the rest of the page stays as the player set it.
	if(baselineVersion < 2){
		const bool rescaled =
			WritePrivateProfileStringA("VR", "RenderScalePercent",
				"100", settingsPath) &&
			WritePrivateProfileStringA("VR",
				"QuestBaselineProfileVersion", "2", settingsPath);
		LOGI("Quest render scale baseline reset to 100%%: result=%s",
		     rescaled ? "applied" : "FAILED");
	}
	int renderScalePercent = (int)GetPrivateProfileIntA(
		"VR", "RenderScalePercent", 100, settingsPath);
	if(renderScalePercent < 100)
		renderScalePercent = 100;
	else if(renderScalePercent > 175)
		renderScalePercent = 175;
	const uint32_t recommendedWidth =
		g.viewConfigs[0].recommendedImageRectWidth;
	const uint32_t recommendedHeight =
		g.viewConfigs[0].recommendedImageRectHeight;
	const uint32_t maxWidth = g.viewConfigs[0].maxImageRectWidth;
	const uint32_t maxHeight = g.viewConfigs[0].maxImageRectHeight;
	g.renderScaleRequestedPercent = renderScalePercent;
	g.renderScaleRecommendedWidth = recommendedWidth;
	g.renderScaleRecommendedHeight = recommendedHeight;
	g.renderScaleRuntimeMaxWidth = maxWidth;
	g.renderScaleRuntimeMaxHeight = maxHeight;
	g.renderScaleSelectedPresetPercent = 0;
	g.renderScaleEffectivePercent = 0.0f;
	g.renderScaleFallbackReason = RENDER_SCALE_FALLBACK_NONE;
	g.previousRenderScaleFallbackRequestedPercent =
		(int)GetPrivateProfileIntA("VR", "RenderScaleLastFallbackRequest",
			0, settingsPath);
	g.previousRenderScaleFallbackPercent =
		(int)GetPrivateProfileIntA("VR", "RenderScaleLastFallbackPercent",
			0, settingsPath);
	g.previousRenderScaleFallbackReason =
		(int)GetPrivateProfileIntA("VR", "RenderScaleLastFallbackReason",
			RENDER_SCALE_FALLBACK_NONE, settingsPath);
	if(recommendedWidth == 0 || recommendedHeight == 0 ||
	   maxWidth < recommendedWidth || maxHeight < recommendedHeight){
		LOGE("invalid OpenXR render extents: recommended %ux%u, max %ux%u",
		     recommendedWidth, recommendedHeight, maxWidth, maxHeight);
		return false;
	}
	LOGI("render scale requested: %d%% (recommended %ux%u, runtime max %ux%u)",
		renderScalePercent, recommendedWidth, recommendedHeight,
		maxWidth, maxHeight);

	uint32_t formatCount = 0;
	xrEnumerateSwapchainFormats(g.session, 0, &formatCount, nullptr);
	std::vector<int64_t> formats(formatCount);
	xrEnumerateSwapchainFormats(g.session, formatCount, &formatCount, formats.data());

	// UNORM before SRGB on purpose. The game writes colours that are already
	// sRGB-encoded, so an sRGB attachment would encode them a second time and
	// wash the whole image out. With UNORM the bytes reach the compositor
	// exactly as the game produced them.
	const int64_t preferred[] = {
		VK_FORMAT_R8G8B8A8_UNORM,
		VK_FORMAT_B8G8R8A8_UNORM,
		VK_FORMAT_R8G8B8A8_SRGB,
		VK_FORMAT_B8G8R8A8_SRGB,
	};
	g.swapchainFormat = 0;
	for(int64_t want : preferred){
		for(int64_t have : formats)
			if(have == want){
				g.swapchainFormat = want;
				break;
			}
		if(g.swapchainFormat != 0)
			break;
	}
	if(g.swapchainFormat == 0){
		LOGE("no supported swapchain format");
		return false;
	}

	// One swapchain with two array layers, not two swapchains. Multiview reads
	// gl_ViewIndex to pick the layer, so both eyes come out of a single pass.
	XrSwapchainCreateInfo info = { XR_TYPE_SWAPCHAIN_CREATE_INFO };
	info.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
	                  XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
	info.format = g.swapchainFormat;
	info.sampleCount = 1;
	info.faceCount = 1;
	info.arraySize = 2;
	info.mipCount = 1;

	// Keep the two axes on one common scale. Independently clamping width and
	// height can distort the projection whenever only one runtime maximum is
	// reached. If the runtime cannot allocate the requested swapchain, retain
	// the persisted request and retry the nearest lower menu presets for this
	// launch only.
	int scaleCandidates[4];
	int scaleCandidateCount = 0;
	scaleCandidates[scaleCandidateCount++] = renderScalePercent;
	static const int lowerScalePresets[] = { 150, 125, 100 };
	for(int preset : lowerScalePresets)
		if(preset < renderScalePercent)
			scaleCandidates[scaleCandidateCount++] = preset;

	uint32_t previousWidth = 0;
	uint32_t previousHeight = 0;
	int selectedScalePercent = 0;
	double selectedEffectiveScalePercent = 0.0;
	for(int candidateIndex = 0;
	    candidateIndex < scaleCandidateCount;
	    candidateIndex++){
		const int candidateScalePercent = scaleCandidates[candidateIndex];
		double uniformScale = (double)candidateScalePercent/100.0;
		const double maxWidthScale = (double)maxWidth/recommendedWidth;
		const double maxHeightScale = (double)maxHeight/recommendedHeight;
		if(uniformScale > maxWidthScale)
			uniformScale = maxWidthScale;
		if(uniformScale > maxHeightScale)
			uniformScale = maxHeightScale;

		uint32_t candidateWidth =
			(uint32_t)(recommendedWidth*uniformScale+0.5);
		uint32_t candidateHeight =
			(uint32_t)(recommendedHeight*uniformScale+0.5);
		// Rounding should already respect the common maximum scale. Keep the
		// final values defensive without deriving a second per-axis scale.
		if(candidateWidth > maxWidth)
			candidateWidth = maxWidth;
		if(candidateHeight > maxHeight)
			candidateHeight = maxHeight;
		const double widthScale =
			(double)candidateWidth/recommendedWidth;
		const double heightScale =
			(double)candidateHeight/recommendedHeight;
		const double candidateEffectiveScalePercent =
			(widthScale < heightScale ? widthScale : heightScale)*100.0;

		if(candidateWidth == previousWidth &&
		   candidateHeight == previousHeight)
			continue;
		previousWidth = candidateWidth;
		previousHeight = candidateHeight;

		info.width = candidateWidth;
		info.height = candidateHeight;
		XrSwapchain candidateSwapchain = XR_NULL_HANDLE;
		const XrResult createResult =
			xrCreateSwapchain(g.session, &info, &candidateSwapchain);
		if(XR_SUCCEEDED(createResult)){
			g.swapchain = candidateSwapchain;
			g.renderWidth = candidateWidth;
			g.renderHeight = candidateHeight;
			selectedScalePercent = candidateScalePercent;
			selectedEffectiveScalePercent =
				candidateEffectiveScalePercent;
			break;
		}
		LOGW("xrCreateSwapchain %ux%u (request %d%%, candidate %d%%, "
		     "effective %.2f%%) failed: %d; trying a lower preset",
			candidateWidth, candidateHeight, renderScalePercent,
			candidateScalePercent, candidateEffectiveScalePercent,
			(int)createResult);
	}
	if(g.swapchain == XR_NULL_HANDLE){
		LOGE("xrCreateSwapchain failed for requested %d%% and all lower presets",
		     renderScalePercent);
		return false;
	}
	g.renderScaleSelectedPresetPercent = selectedScalePercent;
	g.renderScaleEffectivePercent = (float)selectedEffectiveScalePercent;
	if(selectedScalePercent < renderScalePercent)
		g.renderScaleFallbackReason =
			RENDER_SCALE_FALLBACK_SWAPCHAIN_ALLOCATION;
	else if(selectedEffectiveScalePercent+0.5 <
	        (double)renderScalePercent)
		g.renderScaleFallbackReason =
			RENDER_SCALE_FALLBACK_RUNTIME_LIMIT;
	const bool renderScaleFallback =
		g.renderScaleFallbackReason != RENDER_SCALE_FALLBACK_NONE;
	// Keep the user's request intact. The menu exposes REQUEST and ACTIVE
	// separately and highlights this fallback in red. Retrying this OpenXR
	// allocation next launch is safe because it already recovered in-process.
	// Only a later librw allocation failure writes emergency 100% for recovery.
	if(g.renderScaleFallbackReason ==
	   RENDER_SCALE_FALLBACK_SWAPCHAIN_ALLOCATION){
		char requestText[16], actualText[16], reasonText[16];
		snprintf(requestText, sizeof(requestText), "%d", renderScalePercent);
		snprintf(actualText, sizeof(actualText), "%d", selectedScalePercent);
		snprintf(reasonText, sizeof(reasonText), "%d",
			g.renderScaleFallbackReason);
		const bool saved =
			WritePrivateProfileStringA("VR", "RenderScaleLastFallbackRequest",
				requestText, settingsPath) &&
			WritePrivateProfileStringA("VR", "RenderScaleLastFallbackPercent",
				actualText, settingsPath) &&
			WritePrivateProfileStringA("VR", "RenderScaleLastFallbackReason",
				reasonText, settingsPath);
		g.previousRenderScaleFallbackRequestedPercent = renderScalePercent;
		g.previousRenderScaleFallbackPercent = selectedScalePercent;
		g.previousRenderScaleFallbackReason = g.renderScaleFallbackReason;
		if(!saved)
			LOGE("could not persist render-scale fallback status %d%% -> %d%%",
			     renderScalePercent, selectedScalePercent);
		else
			LOGW("render-scale fallback recorded without changing request: %d%% -> %d%%",
			     renderScalePercent, selectedScalePercent);
	}
	LOGI("per-eye render target: %ux%u (requested %d%%, selected %d%%, "
	     "effective %.2f%%, fallback %s)",
		g.renderWidth, g.renderHeight, renderScalePercent,
		selectedScalePercent, selectedEffectiveScalePercent,
		getRenderScaleFallbackReasonName(g.renderScaleFallbackReason));
	if(renderScaleFallback)
		LOGW("render scale fallback active: request=%d%% actual=%.2f%% "
		     "reason=%s",
			renderScalePercent, selectedEffectiveScalePercent,
			getRenderScaleFallbackReasonName(g.renderScaleFallbackReason));

	uint32_t imageCount = 0;
	xrEnumerateSwapchainImages(g.swapchain, 0, &imageCount, nullptr);
	std::vector<XrSwapchainImageVulkan2KHR> xrImages(
		imageCount, { XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR });
	XR_CHECK(xrEnumerateSwapchainImages(
	             g.swapchain, imageCount, &imageCount,
	             (XrSwapchainImageBaseHeader *)xrImages.data()),
	         "xrEnumerateSwapchainImages");

	g.images.resize(imageCount);
	for(uint32_t i = 0; i < imageCount; i++)
		g.images[i].image = xrImages[i].image;
	LOGI("swapchain: %u images, format %lld", imageCount, (long long)g.swapchainFormat);

	// UI overlay swapchain. It accommodates both the compact 512x128 debug
	// strip and the desktop-sized 1024x768 menu without recreating an OpenXR
	// swapchain while the menu is being opened.
	{
		g.debugWidth = 1024;
		g.debugHeight = 768;
		XrSwapchainCreateInfo dinfo = { XR_TYPE_SWAPCHAIN_CREATE_INFO };
		dinfo.usageFlags = XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT |
		                   XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
		dinfo.format = g.swapchainFormat;
		dinfo.sampleCount = 1;
		dinfo.width = (uint32_t)g.debugWidth;
		dinfo.height = (uint32_t)g.debugHeight;
		dinfo.faceCount = 1;
		dinfo.arraySize = 1;
		dinfo.mipCount = 1;
		if(XR_SUCCEEDED(xrCreateSwapchain(g.session, &dinfo, &g.debugSwapchain))){
			uint32_t count = 0;
			xrEnumerateSwapchainImages(g.debugSwapchain, 0, &count, nullptr);
			std::vector<XrSwapchainImageVulkan2KHR> imgs(
				count, { XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR });
			if(XR_SUCCEEDED(xrEnumerateSwapchainImages(
			       g.debugSwapchain, count, &count,
			       (XrSwapchainImageBaseHeader *)imgs.data()))){
				g.debugImages.resize(count);
				for(uint32_t i = 0; i < count; i++)
					g.debugImages[i] = imgs[i].image;
			}
		}else{
			LOGE("debug overlay swapchain unavailable");
			g.debugSwapchain = XR_NULL_HANDLE;
		}
	}
	return true;
}

bool
createDepthBuffer(void)
{
	const VkFormat candidates[] = {
		VK_FORMAT_D24_UNORM_S8_UINT,
		VK_FORMAT_D32_SFLOAT_S8_UINT,
		VK_FORMAT_D32_SFLOAT,
		VK_FORMAT_D16_UNORM,
	};
	bool chosen = false;
	for(VkFormat format : candidates){
		VkFormatProperties properties;
		vkGetPhysicalDeviceFormatProperties(g.physicalDevice, format, &properties);
		if(properties.optimalTilingFeatures &
		   VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT){
			g.depthFormat = format;
			chosen = true;
			break;
		}
	}
	if(!chosen){
		LOGE("no usable depth format");
		return false;
	}

	VkImageCreateInfo imageInfo = { VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
	imageInfo.imageType = VK_IMAGE_TYPE_2D;
	imageInfo.format = g.depthFormat;
	imageInfo.extent = { g.renderWidth, g.renderHeight, 1 };
	imageInfo.mipLevels = 1;
	imageInfo.arrayLayers = 2;
	imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
	imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
	imageInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
	imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	VK_CHECK(vkCreateImage(g.device, &imageInfo, nullptr, &g.depthImage), "vkCreateImage(depth)");

	VkMemoryRequirements requirements;
	vkGetImageMemoryRequirements(g.device, g.depthImage, &requirements);
	uint32_t typeIndex = 0;
	if(!findMemoryType(requirements.memoryTypeBits,
	                   VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &typeIndex))
		return false;

	VkMemoryAllocateInfo allocInfo = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO };
	allocInfo.allocationSize = requirements.size;
	allocInfo.memoryTypeIndex = typeIndex;
	VK_CHECK(vkAllocateMemory(g.device, &allocInfo, nullptr, &g.depthMemory),
	         "vkAllocateMemory(depth)");
	VK_CHECK(vkBindImageMemory(g.device, g.depthImage, g.depthMemory, 0),
	         "vkBindImageMemory(depth)");

	VkImageViewCreateInfo viewInfo = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
	viewInfo.image = g.depthImage;
	viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
	viewInfo.format = g.depthFormat;
	viewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
	viewInfo.subresourceRange.levelCount = 1;
	viewInfo.subresourceRange.layerCount = 2;
	VK_CHECK(vkCreateImageView(g.device, &viewInfo, nullptr, &g.depthView),
	         "vkCreateImageView(depth)");
	return true;
}

bool
createRenderPass(void)
{
	VkAttachmentDescription attachments[2] = {};
	attachments[0].format = (VkFormat)g.swapchainFormat;
	attachments[0].samples = VK_SAMPLE_COUNT_1_BIT;
	attachments[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	attachments[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	attachments[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	attachments[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	attachments[0].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

	attachments[1].format = g.depthFormat;
	attachments[1].samples = VK_SAMPLE_COUNT_1_BIT;
	attachments[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	// Depth is never read after the pass, and discarding it saves the tiler a
	// full writeback of a two-layer depth surface every frame.
	attachments[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	attachments[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	attachments[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

	VkAttachmentReference colourRef = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
	VkAttachmentReference depthRef = { 1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };

	VkSubpassDescription subpass = {};
	subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
	subpass.colorAttachmentCount = 1;
	subpass.pColorAttachments = &colourRef;
	subpass.pDepthStencilAttachment = &depthRef;

	VkSubpassDependency dependency = {};
	dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
	dependency.dstSubpass = 0;
	dependency.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
	                          VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
	dependency.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
	                          VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
	dependency.srcAccessMask = 0;
	dependency.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
	                           VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;

	// Both views in one subpass. The correlation mask tells the driver the two
	// views are spatially coherent, which is what lets the tiler share work.
	const uint32_t viewMask = 0x3;
	const uint32_t correlationMask = 0x3;
	VkRenderPassMultiviewCreateInfo multiview = {
		VK_STRUCTURE_TYPE_RENDER_PASS_MULTIVIEW_CREATE_INFO };
	multiview.subpassCount = 1;
	multiview.pViewMasks = &viewMask;
	multiview.correlationMaskCount = 1;
	multiview.pCorrelationMasks = &correlationMask;

	VkRenderPassCreateInfo info = { VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO };
	info.pNext = &multiview;
	info.attachmentCount = 2;
	info.pAttachments = attachments;
	info.subpassCount = 1;
	info.pSubpasses = &subpass;
	info.dependencyCount = 1;
	info.pDependencies = &dependency;
	VK_CHECK(vkCreateRenderPass(g.device, &info, nullptr, &g.renderPass), "vkCreateRenderPass");
	return true;
}

bool
createPipeline(void)
{
	VkDescriptorSetLayoutBinding uboBinding = {};
	uboBinding.binding = 0;
	uboBinding.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
	uboBinding.descriptorCount = 1;
	uboBinding.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;

	VkDescriptorSetLayoutCreateInfo layoutInfo = {
		VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
	layoutInfo.bindingCount = 1;
	layoutInfo.pBindings = &uboBinding;
	VK_CHECK(vkCreateDescriptorSetLayout(g.device, &layoutInfo, nullptr,
	                                     &g.descriptorSetLayout),
	         "vkCreateDescriptorSetLayout");

	VkPushConstantRange pushRange = {};
	pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
	pushRange.offset = 0;
	pushRange.size = sizeof(PushConstants);

	VkPipelineLayoutCreateInfo pipelineLayoutInfo = {
		VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
	pipelineLayoutInfo.setLayoutCount = 1;
	pipelineLayoutInfo.pSetLayouts = &g.descriptorSetLayout;
	pipelineLayoutInfo.pushConstantRangeCount = 1;
	pipelineLayoutInfo.pPushConstantRanges = &pushRange;
	VK_CHECK(vkCreatePipelineLayout(g.device, &pipelineLayoutInfo, nullptr,
	                                &g.pipelineLayout),
	         "vkCreatePipelineLayout");

	VkShaderModule vertexModule = createShaderModule(kBringupVertSpv, sizeof(kBringupVertSpv));
	VkShaderModule fragmentModule = createShaderModule(kBringupFragSpv, sizeof(kBringupFragSpv));
	if(vertexModule == VK_NULL_HANDLE || fragmentModule == VK_NULL_HANDLE)
		return false;

	VkPipelineShaderStageCreateInfo stages[2] = {};
	stages[0] = { VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO };
	stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
	stages[0].module = vertexModule;
	stages[0].pName = "main";
	stages[1] = { VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO };
	stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
	stages[1].module = fragmentModule;
	stages[1].pName = "main";

	VkVertexInputBindingDescription binding = { 0, sizeof(Vertex),
	                                            VK_VERTEX_INPUT_RATE_VERTEX };
	VkVertexInputAttributeDescription attributes[2] = {
		{ 0, 0, VK_FORMAT_R32G32B32_SFLOAT, (uint32_t)offsetof(Vertex, position) },
		{ 1, 0, VK_FORMAT_R32G32B32_SFLOAT, (uint32_t)offsetof(Vertex, normal) },
	};

	VkPipelineVertexInputStateCreateInfo vertexInput = {
		VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
	vertexInput.vertexBindingDescriptionCount = 1;
	vertexInput.pVertexBindingDescriptions = &binding;
	vertexInput.vertexAttributeDescriptionCount = 2;
	vertexInput.pVertexAttributeDescriptions = attributes;

	VkPipelineInputAssemblyStateCreateInfo inputAssembly = {
		VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
	inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

	VkPipelineViewportStateCreateInfo viewportState = {
		VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
	viewportState.viewportCount = 1;
	viewportState.scissorCount = 1;

	VkPipelineRasterizationStateCreateInfo rasteriser = {
		VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
	rasteriser.polygonMode = VK_POLYGON_MODE_FILL;
	rasteriser.cullMode = VK_CULL_MODE_BACK_BIT;
	// Vulkan's flipped Y makes the winding of the source geometry come out
	// clockwise on screen.
	rasteriser.frontFace = VK_FRONT_FACE_CLOCKWISE;
	rasteriser.lineWidth = 1.0f;

	VkPipelineMultisampleStateCreateInfo multisample = {
		VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
	multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

	VkPipelineDepthStencilStateCreateInfo depthStencil = {
		VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO };
	depthStencil.depthTestEnable = VK_TRUE;
	depthStencil.depthWriteEnable = VK_TRUE;
	depthStencil.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;

	VkPipelineColorBlendAttachmentState blendAttachment = {};
	blendAttachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
	                                 VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;

	VkPipelineColorBlendStateCreateInfo colourBlend = {
		VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
	colourBlend.attachmentCount = 1;
	colourBlend.pAttachments = &blendAttachment;

	const VkDynamicState dynamicStates[] = { VK_DYNAMIC_STATE_VIEWPORT,
	                                         VK_DYNAMIC_STATE_SCISSOR };
	VkPipelineDynamicStateCreateInfo dynamicState = {
		VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
	dynamicState.dynamicStateCount = 2;
	dynamicState.pDynamicStates = dynamicStates;

	VkGraphicsPipelineCreateInfo info = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
	info.stageCount = 2;
	info.pStages = stages;
	info.pVertexInputState = &vertexInput;
	info.pInputAssemblyState = &inputAssembly;
	info.pViewportState = &viewportState;
	info.pRasterizationState = &rasteriser;
	info.pMultisampleState = &multisample;
	info.pDepthStencilState = &depthStencil;
	info.pColorBlendState = &colourBlend;
	info.pDynamicState = &dynamicState;
	info.layout = g.pipelineLayout;
	info.renderPass = g.renderPass;
	info.subpass = 0;

	VkResult result = vkCreateGraphicsPipelines(g.device, VK_NULL_HANDLE, 1, &info,
	                                            nullptr, &g.pipeline);
	vkDestroyShaderModule(g.device, vertexModule, nullptr);
	vkDestroyShaderModule(g.device, fragmentModule, nullptr);
	VK_CHECK(result, "vkCreateGraphicsPipelines");
	return true;
}

bool
createSwapchainImageViews(void)
{
	VkCommandPoolCreateInfo poolInfo = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO };
	poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
	poolInfo.queueFamilyIndex = g.queueFamily;
	VK_CHECK(vkCreateCommandPool(g.device, &poolInfo, nullptr, &g.commandPool),
	         "vkCreateCommandPool");

	for(SwapchainImage &image : g.images){
		VkImageViewCreateInfo viewInfo = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
		viewInfo.image = image.image;
		viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
		viewInfo.format = (VkFormat)g.swapchainFormat;
		viewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
		viewInfo.subresourceRange.levelCount = 1;
		viewInfo.subresourceRange.layerCount = 2;
		VK_CHECK(vkCreateImageView(g.device, &viewInfo, nullptr, &image.view),
		         "vkCreateImageView(colour)");
	}
	return true;
}

bool
createPerImageBringupResources(void)
{
	const uint32_t imageCount = (uint32_t)g.images.size();

	VkDescriptorPoolSize poolSize = { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, imageCount };
	VkDescriptorPoolCreateInfo descriptorPoolInfo = {
		VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO };
	descriptorPoolInfo.maxSets = imageCount;
	descriptorPoolInfo.poolSizeCount = 1;
	descriptorPoolInfo.pPoolSizes = &poolSize;
	VK_CHECK(vkCreateDescriptorPool(g.device, &descriptorPoolInfo, nullptr,
	                                &g.descriptorPool),
	         "vkCreateDescriptorPool");

	for(uint32_t i = 0; i < imageCount; i++){
		SwapchainImage &image = g.images[i];

		const VkImageView attachments[2] = { image.view, g.depthView };
		VkFramebufferCreateInfo framebufferInfo = {
			VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO };
		framebufferInfo.renderPass = g.renderPass;
		framebufferInfo.attachmentCount = 2;
		framebufferInfo.pAttachments = attachments;
		framebufferInfo.width = g.renderWidth;
		framebufferInfo.height = g.renderHeight;
		// Multiview drives the layer count through the view mask, so the
		// framebuffer itself is declared single-layer.
		framebufferInfo.layers = 1;
		VK_CHECK(vkCreateFramebuffer(g.device, &framebufferInfo, nullptr,
		                             &image.framebuffer),
		         "vkCreateFramebuffer");

		VkCommandBufferAllocateInfo commandInfo = {
			VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO };
		commandInfo.commandPool = g.commandPool;
		commandInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
		commandInfo.commandBufferCount = 1;
		VK_CHECK(vkAllocateCommandBuffers(g.device, &commandInfo, &image.commandBuffer),
		         "vkAllocateCommandBuffers");

		VkFenceCreateInfo fenceInfo = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
		fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;
		VK_CHECK(vkCreateFence(g.device, &fenceInfo, nullptr, &image.fence),
		         "vkCreateFence");

		if(!createBuffer(sizeof(Mat4) * 2, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
		                 VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
		                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
		                 &image.uniformBuffer, &image.uniformMemory))
			return false;
		VK_CHECK(vkMapMemory(g.device, image.uniformMemory, 0, sizeof(Mat4) * 2, 0,
		                     &image.uniformMapped),
		         "vkMapMemory(uniform)");

		VkDescriptorSetAllocateInfo setInfo = {
			VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO };
		setInfo.descriptorPool = g.descriptorPool;
		setInfo.descriptorSetCount = 1;
		setInfo.pSetLayouts = &g.descriptorSetLayout;
		VK_CHECK(vkAllocateDescriptorSets(g.device, &setInfo, &image.descriptorSet),
		         "vkAllocateDescriptorSets");

		VkDescriptorBufferInfo bufferInfo = { image.uniformBuffer, 0, sizeof(Mat4) * 2 };
		VkWriteDescriptorSet write = { VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
		write.dstSet = image.descriptorSet;
		write.dstBinding = 0;
		write.descriptorCount = 1;
		write.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
		write.pBufferInfo = &bufferInfo;
		vkUpdateDescriptorSets(g.device, 1, &write, 0, nullptr);
	}
	return true;
}

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------

void
drawScene(VkCommandBuffer commandBuffer)
{
	struct Instance { float x, y, z, sx, sy, sz, r, gr, b; };
	// A floor slab, a marker directly ahead, and a ring the head can be turned
	// through. Enough to read tracking, stereo separation and depth by eye.
	static const Instance instances[] = {
		{  0.0f, -0.05f,  0.0f, 8.0f, 0.1f, 8.0f, 0.16f, 0.17f, 0.22f },
		{  0.0f,  1.2f,  -2.0f, 0.3f, 0.3f, 0.3f, 0.95f, 0.35f, 0.55f },
		{  2.0f,  0.5f,   0.0f, 0.4f, 1.0f, 0.4f, 0.25f, 0.70f, 0.95f },
		{ -2.0f,  0.5f,   0.0f, 0.4f, 1.0f, 0.4f, 0.25f, 0.70f, 0.95f },
		{  0.0f,  0.5f,   2.0f, 0.4f, 1.0f, 0.4f, 0.95f, 0.75f, 0.25f },
		{  1.4f,  0.5f,  -1.4f, 0.4f, 1.0f, 0.4f, 0.40f, 0.90f, 0.45f },
		{ -1.4f,  0.5f,  -1.4f, 0.4f, 1.0f, 0.4f, 0.40f, 0.90f, 0.45f },
		{  1.4f,  0.5f,   1.4f, 0.4f, 1.0f, 0.4f, 0.85f, 0.85f, 0.35f },
		{ -1.4f,  0.5f,   1.4f, 0.4f, 1.0f, 0.4f, 0.85f, 0.85f, 0.35f },
	};

	for(const Instance &instance : instances){
		PushConstants push;
		push.model = translationScale(instance.x, instance.y, instance.z,
		                              instance.sx, instance.sy, instance.sz);
		push.tint[0] = instance.r;
		push.tint[1] = instance.gr;
		push.tint[2] = instance.b;
		push.tint[3] = 1.0f;
		vkCmdPushConstants(commandBuffer, g.pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT,
		                   0, sizeof(push), &push);
		vkCmdDrawIndexed(commandBuffer,
		                 (uint32_t)(sizeof(kCubeIndices)/sizeof(kCubeIndices[0])),
		                 1, 0, 0, 0);
	}
}

// Returns false when nothing was rendered. The caller must not submit a
// projection layer in that case: claiming a layer whose swapchain image was
// never acquired makes the compositor drop the frame, and Horizon OS replaces
// the app with its "still running" panel.
bool
renderLayer(const XrView views[2])
{
	uint32_t imageIndex = 0;
	XrSwapchainImageAcquireInfo acquireInfo = { XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
	const XrResult acquired = xrAcquireSwapchainImage(g.swapchain, &acquireInfo,
	                                                  &imageIndex);
	if(XR_FAILED(acquired)){
		LOGE("xrAcquireSwapchainImage failed: %d", (int)acquired);
		return false;
	}

	XrSwapchainImageWaitInfo waitInfo = { XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
	waitInfo.timeout = XR_INFINITE_DURATION;
	if(XR_FAILED(xrWaitSwapchainImage(g.swapchain, &waitInfo))){
		XrSwapchainImageReleaseInfo releaseInfo = { XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
		xrReleaseSwapchainImage(g.swapchain, &releaseInfo);
		LOGE("xrWaitSwapchainImage failed");
		return false;
	}

	SwapchainImage &image = g.images[imageIndex];

	Mat4 viewProj[2];
	XrFovf renderFov[2] = { views[0].fov, views[1].fov };
	const float scopeZoom = androidgame::VrScopeZoomFactor();
	for(int eye = 0; eye < 2; eye++){
		if(scopeZoom > 1.0f){
			renderFov[eye].angleLeft =
				atanf(tanf(renderFov[eye].angleLeft)/scopeZoom);
			renderFov[eye].angleRight =
				atanf(tanf(renderFov[eye].angleRight)/scopeZoom);
			renderFov[eye].angleUp =
				atanf(tanf(renderFov[eye].angleUp)/scopeZoom);
			renderFov[eye].angleDown =
				atanf(tanf(renderFov[eye].angleDown)/scopeZoom);
		}
		const Mat4 projection = projectionFromFov(
			renderFov[eye], 0.05f, 1000.0f);
		const Mat4 viewMatrix = viewFromPose(views[eye].pose);
		viewProj[eye] = multiply(projection, viewMatrix);
	}

	// With a renderer installed the game owns the frame: it records and submits
	// through librw's Vulkan backend, so none of the bring-up scene's command
	// buffer, fence or descriptor state is touched.
	if(g.frameRenderer != nullptr){
		float matrices[2][16];
		memcpy(matrices[0], viewProj[0].m, sizeof(matrices[0]));
		memcpy(matrices[1], viewProj[1].m, sizeof(matrices[1]));

		// Head pose: the midpoint between the eyes, with the left eye's
		// orientation. Anchoring 2D content to one eye instead would make the
		// panel swing as the head rolls.
		XrPosef head = views[0].pose;
		head.position.x = (views[0].pose.position.x + views[1].pose.position.x) * 0.5f;
		head.position.y = (views[0].pose.position.y + views[1].pose.position.y) * 0.5f;
		head.position.z = (views[0].pose.position.z + views[1].pose.position.z) * 0.5f;

		// The plane has to subtend exactly what the game projected with, or a
		// screen coordinate maps to the wrong direction and world sprites
		// drift as the player moves. viewWindow holds the tangents of the
		// half angles, so the full width at distance d is 2*d*viewWindow.x.
		float viewWindowX = 0.6f, viewWindowY = 0.6f;
		androidgame::GetIm2DViewWindow(&viewWindowX, &viewWindowY);
		const float im2dDistance = 2.0f;
		const Mat4 im2dWorld = im2dPlane(head, (float)g.renderWidth,
		                                 (float)g.renderHeight, im2dDistance,
		                                 2.0f*im2dDistance*viewWindowX,
		                                 2.0f*im2dDistance*viewWindowY);
		const float headPos[3] = {
			head.position.x, head.position.y, head.position.z
		};
		// Head yaw: where the head's forward (-Z rotated by the orientation)
		// lands in the horizontal plane. atan2(-fx, -fz) is 0 facing -Z and
		// grows turning left, matching a right-handed rotation about +Y.
		const XrQuaternionf &hq = head.orientation;
		const float fx = -(2.0f*(hq.x*hq.z + hq.y*hq.w));
		const float fz = -(1.0f - 2.0f*(hq.x*hq.x + hq.y*hq.y));
		const float headYaw = atan2f(-fx, -fz);
		const float headQuat[4] = { hq.x, hq.y, hq.z, hq.w };
		// The eye fov drives the game's sprite mathematics, mirroring the
		// desktop BeginEye handing the game an eye fov: coronas and other
		// screen-space effects size themselves from it.
		const float eyeFovDeg =
			(renderFov[0].angleRight-renderFov[0].angleLeft)*57.29578f;
		float eyePos[2][3];
		float eyeQuat[2][4];
		for(int eye = 0; eye < 2; eye++){
			eyePos[eye][0] = views[eye].pose.position.x;
			eyePos[eye][1] = views[eye].pose.position.y;
			eyePos[eye][2] = views[eye].pose.position.z;
			eyeQuat[eye][0] = views[eye].pose.orientation.x;
			eyeQuat[eye][1] = views[eye].pose.orientation.y;
			eyeQuat[eye][2] = views[eye].pose.orientation.z;
			eyeQuat[eye][3] = views[eye].pose.orientation.w;
		}
		g.frameRenderer(image.image, image.view, matrices, im2dWorld.m,
		                im2dDistance, headPos, headYaw, headQuat, eyeFovDeg,
		                eyePos, eyeQuat);

		XrSwapchainImageReleaseInfo releaseInfo = { XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
		xrReleaseSwapchainImage(g.swapchain, &releaseInfo);
		return true;
	}

#ifndef MIAMIVR_BRINGUP
	// Release builds deliberately do not allocate the standalone bring-up
	// depth/pipeline resources. android_main installs the librw callback before
	// the first frame; fail closed if that contract is ever broken instead of
	// dereferencing null Vulkan handles.
	XrSwapchainImageReleaseInfo releaseInfo = {
		XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
	xrReleaseSwapchainImage(g.swapchain, &releaseInfo);
	LOGE("release frame reached without an installed game renderer");
	return false;
#else
	vkWaitForFences(g.device, 1, &image.fence, VK_TRUE, UINT64_MAX);
	vkResetFences(g.device, 1, &image.fence);
	memcpy(image.uniformMapped, viewProj, sizeof(viewProj));

	VkCommandBufferBeginInfo beginInfo = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
	beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	vkResetCommandBuffer(image.commandBuffer, 0);
	vkBeginCommandBuffer(image.commandBuffer, &beginInfo);

	VkClearValue clears[2] = {};
	clears[0].color = { { 0.05f, 0.06f, 0.10f, 1.0f } };
	clears[1].depthStencil = { 1.0f, 0 };

	VkRenderPassBeginInfo passInfo = { VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO };
	passInfo.renderPass = g.renderPass;
	passInfo.framebuffer = image.framebuffer;
	passInfo.renderArea.extent = { g.renderWidth, g.renderHeight };
	passInfo.clearValueCount = 2;
	passInfo.pClearValues = clears;
	vkCmdBeginRenderPass(image.commandBuffer, &passInfo, VK_SUBPASS_CONTENTS_INLINE);

	VkViewport viewport = { 0.0f, 0.0f, (float)g.renderWidth, (float)g.renderHeight,
	                        0.0f, 1.0f };
	VkRect2D scissor = { { 0, 0 }, { g.renderWidth, g.renderHeight } };
	vkCmdSetViewport(image.commandBuffer, 0, 1, &viewport);
	vkCmdSetScissor(image.commandBuffer, 0, 1, &scissor);

	vkCmdBindPipeline(image.commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS, g.pipeline);
	vkCmdBindDescriptorSets(image.commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
	                        g.pipelineLayout, 0, 1, &image.descriptorSet, 0, nullptr);
	const VkDeviceSize offset = 0;
	vkCmdBindVertexBuffers(image.commandBuffer, 0, 1, &g.vertexBuffer, &offset);
	vkCmdBindIndexBuffer(image.commandBuffer, g.indexBuffer, 0, VK_INDEX_TYPE_UINT16);

	drawScene(image.commandBuffer);

	vkCmdEndRenderPass(image.commandBuffer);
	vkEndCommandBuffer(image.commandBuffer);

	VkSubmitInfo submit = { VK_STRUCTURE_TYPE_SUBMIT_INFO };
	submit.commandBufferCount = 1;
	submit.pCommandBuffers = &image.commandBuffer;
	vkQueueSubmit(g.queue, 1, &submit, image.fence);

	XrSwapchainImageReleaseInfo releaseInfo = { XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
	xrReleaseSwapchainImage(g.swapchain, &releaseInfo);
	return true;
#endif
}

bool
requestPreferredDisplayRefreshRate(void)
{
	if(!g.hasRefreshRateExt || g.enumerateRefreshRates == nullptr ||
	   g.getRefreshRate == nullptr || g.requestRefreshRate == nullptr)
		return false;

	uint32_t count = 0;
	XrResult result =
		g.enumerateRefreshRates(g.session, 0, &count, nullptr);
	if(XR_FAILED(result) || count == 0){
		// Some Horizon OS builds return an empty rate list. Request the
		// target directly and let the runtime validate it; unsupported
		// values fail cleanly with DISPLAY_REFRESH_RATE_UNSUPPORTED.
		result = g.requestRefreshRate(g.session, g.targetRefreshRateHz);
		float actual = 0.0f;
		if(XR_SUCCEEDED(g.getRefreshRate(g.session, &actual)) &&
		   actual > 0.0f)
			g.currentRefreshRateHz = actual;
		LOGI("display refresh direct request %.1f Hz: result %d, "
		     "now %.1f Hz", g.targetRefreshRateHz, (int)result,
		     g.currentRefreshRateHz);
		return XR_SUCCEEDED(result);
	}

	std::vector<float> rates(count);
	result = g.enumerateRefreshRates(g.session, count, &count, rates.data());
	if(XR_FAILED(result)){
		LOGE("display refresh list failed: %d", (int)result);
		return false;
	}

	float target = rates[0];
	float targetDistance = fabsf(target - g.targetRefreshRateHz);
	for(uint32_t i = 0; i < count; i++){
		LOGI("display refresh offered[%u] = %.1f Hz", i, rates[i]);
		const float distance =
			fabsf(rates[i] - g.targetRefreshRateHz);
		if(distance < targetDistance){
			target = rates[i];
			targetDistance = distance;
		}
	}

	float before = 0.0f;
	const XrResult beforeResult = g.getRefreshRate(g.session, &before);
	result = g.requestRefreshRate(g.session, target);
	float after = 0.0f;
	const XrResult afterResult = g.getRefreshRate(g.session, &after);
	if(XR_SUCCEEDED(afterResult) && after > 0.0f)
		g.currentRefreshRateHz = after;
	else if(XR_SUCCEEDED(beforeResult) && before > 0.0f)
		g.currentRefreshRateHz = before;
	LOGI("display refresh request: current %.1f (%d), target %.1f, "
	     "result %d, immediate %.1f (%d)",
	     before, (int)beforeResult, target, (int)result,
	     after, (int)afterResult);
	return XR_SUCCEEDED(result);
}

const char *
performanceModeName(int mode)
{
	switch(mode){
	case PERFORMANCE_MODE_AUTO: return "Auto";
	case PERFORMANCE_MODE_SUSTAINED_HIGH: return "SustainedHigh";
	case PERFORMANCE_MODE_BOOST: return "Boost";
	default: return "Unknown";
	}
}

const char *
performanceDomainName(XrPerfSettingsDomainEXT domain)
{
	switch(domain){
	case XR_PERF_SETTINGS_DOMAIN_CPU_EXT: return "CPU";
	case XR_PERF_SETTINGS_DOMAIN_GPU_EXT: return "GPU";
	default: return "unknown";
	}
}

const char *
performanceSubDomainName(XrPerfSettingsSubDomainEXT subDomain)
{
	switch(subDomain){
	case XR_PERF_SETTINGS_SUB_DOMAIN_COMPOSITING_EXT: return "compositing";
	case XR_PERF_SETTINGS_SUB_DOMAIN_RENDERING_EXT: return "rendering";
	case XR_PERF_SETTINGS_SUB_DOMAIN_THERMAL_EXT: return "thermal";
	default: return "unknown";
	}
}

static constexpr long long kPerformanceBoostDurationNs = 25LL * 1000000000LL;
static constexpr long long kPerformanceStepDownRetryNs = 1LL * 1000000000LL;

long long
monotonicTimeNs(void)
{
	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	return (long long)now.tv_sec * 1000000000LL + now.tv_nsec;
}

bool
setCpuPerformanceLevel(XrPerfSettingsLevelEXT level, const char *reason)
{
	if(!g.hasPerformanceSettingsExt || g.setPerformanceLevel == nullptr ||
	   g.session == XR_NULL_HANDLE || !g.running)
		return false;
	const XrResult result = g.setPerformanceLevel(
		g.session, XR_PERF_SETTINGS_DOMAIN_CPU_EXT, level);
	LOGI("OpenXR CPU performance %s: level=%d result=%d",
	     reason, (int)level, (int)result);
	if(XR_SUCCEEDED(result))
		g.cpuPerformanceHintSucceededThisSession = true;
	return XR_SUCCEEDED(result);
}

bool
setGpuPerformanceLevel(XrPerfSettingsLevelEXT level, const char *reason)
{
	if(!g.hasPerformanceSettingsExt || g.setPerformanceLevel == nullptr ||
	   g.session == XR_NULL_HANDLE || !g.running)
		return false;
	const XrResult result = g.setPerformanceLevel(
		g.session, XR_PERF_SETTINGS_DOMAIN_GPU_EXT, level);
	LOGI("OpenXR GPU performance %s: level=%d result=%d",
	     reason, (int)level, (int)result);
	if(XR_SUCCEEDED(result))
		g.gpuPerformanceHintSucceededThisSession = true;
	return XR_SUCCEEDED(result);
}

bool
applyGpuPerformanceMode(bool force)
{
	if(!g.hasPerformanceSettingsExt || g.setPerformanceLevel == nullptr ||
	   g.session == XR_NULL_HANDLE || !g.running)
		return false;
	const int requested = g.requestedGpuPerformanceMode;
	if(!force && g.activeGpuPerformanceMode == requested)
		return true;
	if(requested == PERFORMANCE_MODE_AUTO &&
	   !g.gpuPerformanceHintSucceededThisSession){
		g.activeGpuPerformanceMode = PERFORMANCE_MODE_AUTO;
		LOGI("OpenXR GPU performance Auto: no GPU hint issued");
		return true;
	}
	// OpenXR has no clear-hint operation. Returning to Auto after an explicit
	// request uses Sustained High until the next process/session restart.
	const XrPerfSettingsLevelEXT level =
		requested == PERFORMANCE_MODE_BOOST ?
			XR_PERF_SETTINGS_LEVEL_BOOST_EXT :
			XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT;
	const bool ok = setGpuPerformanceLevel(level,
		performanceModeName(requested));
	g.activeGpuPerformanceMode = ok ?
		(requested == PERFORMANCE_MODE_AUTO ?
		 PERFORMANCE_MODE_SUSTAINED_HIGH : requested) : -1;
	return ok;
}

void
finishPerformanceBoost(const char *reason, bool thermal)
{
	const bool wasBoostActive = g.cpuBoostActive;
	const int returnMode =
		g.boostReturnMode == PERFORMANCE_MODE_SUSTAINED_HIGH ?
			PERFORMANCE_MODE_SUSTAINED_HIGH : PERFORMANCE_MODE_AUTO;
	const bool steppedDown = setCpuPerformanceLevel(
		XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT, reason);
	g.requestedPerformanceMode = returnMode;
	if(thermal)
		g.boostThermallyBlocked = true;
	if(steppedDown){
		g.activePerformanceMode = PERFORMANCE_MODE_SUSTAINED_HIGH;
		g.cpuBoostActive = false;
		g.boostExpiryDisplayTime = 0;
		g.boostExpiryMonotonicNs = 0;
		LOGW("OpenXR CPU Boost ended (%s); requested mode restored to %s%s",
		     reason, performanceModeName(returnMode),
		     thermal ? "; Boost blocked until a new session" : "");
	}else if(wasBoostActive){
		// A transient runtime failure must not leave the last accepted Boost
		// hint active indefinitely. Keep the expiry pump armed and retry the
		// safe level at a low rate instead of spamming the OpenXR call.
		g.activePerformanceMode = PERFORMANCE_MODE_BOOST;
		g.cpuBoostActive = true;
		g.boostExpiryDisplayTime = g.predictedDisplayTime > 0 ?
			g.predictedDisplayTime + kPerformanceStepDownRetryNs : 0;
		g.boostExpiryMonotonicNs =
			monotonicTimeNs() + kPerformanceStepDownRetryNs;
		LOGW("OpenXR CPU Boost step-down failed (%s); retrying in one second",
		     reason);
	}else{
		g.activePerformanceMode = -1;
		g.cpuBoostActive = false;
		g.boostExpiryDisplayTime = 0;
		g.boostExpiryMonotonicNs = 0;
	}
}

// CPU-only on purpose. Traffic/render submission is CPU-bound; touching the
// GPU policy would add heat without addressing the measured bottleneck.
bool
applyPerformanceMode(bool force)
{
	if(!g.hasPerformanceSettingsExt || g.setPerformanceLevel == nullptr ||
	   g.session == XR_NULL_HANDLE || !g.running)
		return false;

	const int requested = g.requestedPerformanceMode;
	if(requested == PERFORMANCE_MODE_AUTO){
		if(!g.cpuPerformanceHintSucceededThisSession){
			g.activePerformanceMode = PERFORMANCE_MODE_AUTO;
			if(!g.performanceAutoLogged){
				LOGI("OpenXR performance mode Auto: no CPU hint issued");
				g.performanceAutoLogged = true;
			}
			return true;
		}

		// XR_EXT_performance_settings has no clear/default call. After any
		// successful CPU hint, Auto therefore means the safe sustained level
		// until the next session restores the runtime's untouched policy.
		const bool ok = setCpuPerformanceLevel(
			XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT,
			"Auto safe fallback");
		if(ok){
			g.activePerformanceMode = PERFORMANCE_MODE_SUSTAINED_HIGH;
			g.cpuBoostActive = false;
			g.boostExpiryDisplayTime = 0;
			g.boostExpiryMonotonicNs = 0;
		}else if(g.cpuBoostActive){
			// Preserve the retry pump if this Auto request is the return path
			// from a Boost whose first safe-level request was rejected.
			g.activePerformanceMode = PERFORMANCE_MODE_BOOST;
			g.boostExpiryDisplayTime = g.predictedDisplayTime > 0 ?
				g.predictedDisplayTime + kPerformanceStepDownRetryNs : 0;
			g.boostExpiryMonotonicNs =
				monotonicTimeNs() + kPerformanceStepDownRetryNs;
		}else
			g.activePerformanceMode = -1;
		if(!force)
			LOGW("OpenXR performance Auto requested after a CPU hint; "
			     "full runtime default returns after application restart");
		return ok;
	}

	if(requested == PERFORMANCE_MODE_BOOST && g.boostThermallyBlocked){
		LOGW("OpenXR CPU Boost rejected: thermally blocked until a new session");
		g.requestedPerformanceMode = g.boostReturnMode;
		return false;
	}
	if(requested == PERFORMANCE_MODE_BOOST && g.cpuBoostActive &&
	   g.boostExpiryMonotonicNs > 0 &&
	   monotonicTimeNs() >= g.boostExpiryMonotonicNs){
		finishPerformanceBoost("25 second timeout", false);
		return true;
	}
	if(!force && g.activePerformanceMode == requested)
		return true;

	const XrPerfSettingsLevelEXT cpuLevel =
		requested == PERFORMANCE_MODE_BOOST ?
			XR_PERF_SETTINGS_LEVEL_BOOST_EXT :
			XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT;
	const bool ok = setCpuPerformanceLevel(
		cpuLevel, performanceModeName(requested));
	if(!ok){
		g.activePerformanceMode = -1;
		return false;
	}
	g.activePerformanceMode = requested;
	if(requested == PERFORMANCE_MODE_BOOST){
		// Reasserting the hint after READY/FOCUSED must never extend the 25 s
		// diagnostic window.
		if(!g.cpuBoostActive){
			g.cpuBoostActive = true;
			g.boostExpiryMonotonicNs =
				monotonicTimeNs() + kPerformanceBoostDurationNs;
			g.boostExpiryDisplayTime = g.predictedDisplayTime > 0 ?
				g.predictedDisplayTime + kPerformanceBoostDurationNs : 0;
			LOGI("OpenXR CPU Boost armed for at most 25 seconds");
		}
	}else{
		g.cpuBoostActive = false;
		g.boostExpiryDisplayTime = 0;
		g.boostExpiryMonotonicNs = 0;
	}
	return true;
}

} // namespace

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------

bool
create(android_app *app)
{
	// create() is called by gameThreadMain, the single thread which performs
	// both CGame::Step and render submission. gettid supplies the kernel TID
	// required by XR_KHR_android_thread_settings (not pthread_t).
	g.applicationMainThreadId = (uint32_t)syscall(SYS_gettid);
	LOGI("OpenXR application-main candidate tid=%u (game/render thread)",
	     g.applicationMainThreadId);
	if(!initialiseLoader(app)) return false;
	if(!createInstance(app)) return false;
	if(!createVulkan()) return false;
	if(!createSession()) return false;
	// Action sets must be attached before the first xrSyncActions and can
	// never be attached twice, so this belongs here rather than in the frame
	// loop.
	if(!createActions()) return false;
	if(!createSwapchain()) return false;
	// The full game renderer only needs the OpenXR colour views and this
	// command pool (the latter also uploads the debug/menu quad). Keep the
	// large two-eye depth image and the rest of the standalone bring-up
	// renderer out of release builds so they do not compete with librw's own
	// full-resolution scene/depth allocations during startup.
	if(!createSwapchainImageViews()) return false;
#ifdef MIAMIVR_BRINGUP
	if(!createDepthBuffer()) return false;
	if(!createRenderPass()) return false;
	if(!createPipeline()) return false;
	if(!createPerImageBringupResources()) return false;

	if(!uploadThroughHostBuffer(kCubeVertices, sizeof(kCubeVertices),
	                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
	                            &g.vertexBuffer, &g.vertexMemory))
		return false;
	if(!uploadThroughHostBuffer(kCubeIndices, sizeof(kCubeIndices),
	                            VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
	                            &g.indexBuffer, &g.indexMemory))
		return false;
#else
	LOGI("release renderer bootstrap: standalone full-resolution depth/pipeline skipped");
#endif

	LOGI("OpenXR/Vulkan session ready");
	return true;
}

bool
getContext(GraphicsContext *out)
{
	if(out == nullptr || g.device == VK_NULL_HANDLE)
		return false;
	out->instance = g.vkInstance;
	out->physicalDevice = g.physicalDevice;
	out->device = g.device;
	out->fragmentStoresAndAtomicsEnabled = g.fragmentStoresAndAtomicsEnabled;
	out->queue = g.queue;
	out->queueFamilyIndex = g.queueFamily;
	out->width = g.renderWidth;
	out->height = g.renderHeight;
	out->renderScaleEffectivePercent = g.renderScaleEffectivePercent;
	out->viewCount = 2;
	out->colourFormat = (VkFormat)g.swapchainFormat;
	return true;
}

bool
getRenderScaleStatus(RenderScaleStatus *out)
{
	if(out == nullptr || g.renderWidth == 0 || g.renderHeight == 0)
		return false;
	out->requestedPercent = g.renderScaleRequestedPercent;
	out->selectedPresetPercent = g.renderScaleSelectedPresetPercent;
	out->effectivePercent = g.renderScaleEffectivePercent;
	out->recommendedWidth = g.renderScaleRecommendedWidth;
	out->recommendedHeight = g.renderScaleRecommendedHeight;
	out->actualWidth = g.renderWidth;
	out->actualHeight = g.renderHeight;
	out->runtimeMaxWidth = g.renderScaleRuntimeMaxWidth;
	out->runtimeMaxHeight = g.renderScaleRuntimeMaxHeight;
	out->fallbackReason = g.renderScaleFallbackReason;
	out->previousFallbackRequestedPercent =
		g.previousRenderScaleFallbackRequestedPercent;
	out->previousFallbackPercent = g.previousRenderScaleFallbackPercent;
	out->previousFallbackReason = g.previousRenderScaleFallbackReason;
	return true;
}

const char *
getRenderScaleFallbackReasonName(int reason)
{
	switch(reason){
	case RENDER_SCALE_FALLBACK_NONE:
		return "NONE";
	case RENDER_SCALE_FALLBACK_RUNTIME_LIMIT:
		return "RUNTIME LIMIT";
	case RENDER_SCALE_FALLBACK_SWAPCHAIN_ALLOCATION:
		return "SWAPCHAIN ALLOCATION";
	case RENDER_SCALE_FALLBACK_GAME_RENDERER_ALLOCATION:
		return "GAME RENDERER ALLOCATION";
	default:
		return "UNKNOWN";
	}
}

void
confirmRenderScaleRendererReady(void)
{
	// Do not clear a current fallback, and keep the most recent recovery note
	// visible while running at the conservative 100% value chosen for it.
	if(g.renderScaleFallbackReason != RENDER_SCALE_FALLBACK_NONE ||
	   g.renderScaleRequestedPercent <= 100 ||
	   g.previousRenderScaleFallbackReason == RENDER_SCALE_FALLBACK_NONE)
		return;

	char settingsPath[512];
	snprintf(settingsPath, sizeof(settingsPath), "%s/vr_settings.ini",
		platform::gameDataRoot());
	const bool cleared =
		WritePrivateProfileStringA("VR", "RenderScaleLastFallbackRequest",
			"0", settingsPath) &&
		WritePrivateProfileStringA("VR", "RenderScaleLastFallbackPercent",
			"0", settingsPath) &&
		WritePrivateProfileStringA("VR", "RenderScaleLastFallbackReason",
			"0", settingsPath);
	if(cleared){
		LOGI("complete renderer confirmed at %.2f%%; cleared old fallback history",
		     g.renderScaleEffectivePercent);
		g.previousRenderScaleFallbackRequestedPercent = 0;
		g.previousRenderScaleFallbackPercent = 0;
		g.previousRenderScaleFallbackReason = RENDER_SCALE_FALLBACK_NONE;
	}else
		LOGW("complete renderer succeeded but fallback history could not be cleared");
}

void
setPerformanceMetricsEnabled(bool enabled)
{
	if(!g.hasPerformanceMetricsExt || g.session == XR_NULL_HANDLE ||
	   g.setPerformanceMetricsState == nullptr)
		return;
	if(g.performanceMetricsEnabled == enabled)
		return;

	XrPerformanceMetricsStateMETA state = {
		XR_TYPE_PERFORMANCE_METRICS_STATE_META };
	state.enabled = enabled ? XR_TRUE : XR_FALSE;
	const XrResult result =
		g.setPerformanceMetricsState(g.session, &state);
	if(XR_SUCCEEDED(result)){
		g.performanceMetricsEnabled = enabled;
		g.appCpuFrameTimeValid = false;
		g.appGpuFrameTimeValid = false;
		LOGI("XR_META performance metrics %s",
		     enabled ? "enabled" : "disabled");
	}else
		LOGE("xrSetPerformanceMetricsStateMETA(%d) failed: %d",
		     enabled ? 1 : 0, (int)result);
}

bool
getPerformanceMetrics(PerformanceMetrics *out)
{
	if(out == nullptr)
		return false;
	out->appCpuFrameMs = g.appCpuFrameTimeMs;
	out->appGpuFrameMs = g.appGpuFrameTimeMs;
	out->displayRefreshRateHz = g.currentRefreshRateHz;
	out->appCpuFrameValid = g.performanceMetricsEnabled &&
		g.appCpuFrameTimeValid;
	out->appGpuFrameValid = g.performanceMetricsEnabled &&
		g.appGpuFrameTimeValid;
	return g.hasPerformanceMetricsExt;
}

long long
getPredictedDisplayTimeNs(void)
{
	return g.lastPredictedDisplayTimeNs;
}

void
setDebugOverlay(const unsigned char *rgba, int width, int height)
{
	const bool validSize =
		width > 0 && height > 0 &&
		width <= g.debugWidth && height <= g.debugHeight;
	const bool wasVisible = g.debugVisible;
	const bool sameContentSize =
		width == g.debugContentWidth && height == g.debugContentHeight;
	g.debugVisible = rgba != nullptr && validSize;
	if(rgba == nullptr || g.debugSwapchain == XR_NULL_HANDLE ||
	   g.commandPool == VK_NULL_HANDLE || !validSize)
		return;
	// The compact profiler changes slowly and its old implementation uploaded
	// 256 KiB through a separate queue submit + CPU fence wait every frame.
	// That measurement perturbed the workload it was meant to observe. Keep
	// full 1024x768 menus frame-responsive, but refresh compact diagnostics at
	// 2 Hz. Visibility and size transitions always upload immediately. The
	// Uploads are submitted asynchronously below. A slower refresh still keeps
	// the diagnostic probe out of nearly every timing window.
	const bool compact = width <= 512;
	const XrTime now = g.predictedDisplayTime;
	const XrTime compactInterval = (XrTime)500000000;
	if(compact && wasVisible && sameContentSize &&
	   g.lastCompactDebugUploadTime != 0 && now != 0 &&
	   now-g.lastCompactDebugUploadTime < compactInterval)
		return;
	const VkDeviceSize capacity =
		(VkDeviceSize)g.debugWidth * g.debugHeight * 4;
	if(g.debugStaging == VK_NULL_HANDLE){
		if(!createBuffer(capacity, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
		                 VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
		                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
		                 &g.debugStaging, &g.debugStagingMemory))
			return;
		if(vkMapMemory(g.device, g.debugStagingMemory, 0, capacity, 0,
		               &g.debugStagingMapped) != VK_SUCCESS)
			return;

		VkCommandBufferAllocateInfo commandInfo = {};
		commandInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
		commandInfo.commandPool = g.commandPool;
		commandInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
		commandInfo.commandBufferCount = 1;
		vkAllocateCommandBuffers(g.device, &commandInfo, &g.debugCommand);
		VkFenceCreateInfo fenceInfo = {};
		fenceInfo.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
		vkCreateFence(g.device, &fenceInfo, nullptr, &g.debugFence);
	}
	if(g.debugStagingMapped == nullptr || g.debugCommand == VK_NULL_HANDLE)
		return;

	// Never stop the game thread for the profiler/settings quad. The previous
	// upload normally completes long before the next compact refresh; a large
	// menu may need to skip one update on a busy frame, which is preferable to
	// missing an immersive display frame.
	if(g.debugSubmissionPending){
		const VkResult status = vkGetFenceStatus(g.device, g.debugFence);
		if(status == VK_NOT_READY)
			return;
		if(status != VK_SUCCESS){
			LOGE("debug overlay fence status failed: %d", (int)status);
			return;
		}
		g.debugSubmissionPending = false;
	}

	if(compact)
		g.lastCompactDebugUploadTime = now;
	g.debugContentWidth = width;
	g.debugContentHeight = height;
	const VkDeviceSize contentSize =
		(VkDeviceSize)g.debugContentWidth * g.debugContentHeight * 4;
	memcpy(g.debugStagingMapped, rgba, (size_t)contentSize);

	uint32_t imageIndex = 0;
	XrSwapchainImageAcquireInfo acquireInfo = { XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
	if(XR_FAILED(xrAcquireSwapchainImage(g.debugSwapchain, &acquireInfo, &imageIndex)))
		return;
	XrSwapchainImageWaitInfo waitInfo = { XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
	waitInfo.timeout = XR_INFINITE_DURATION;
	XrSwapchainImageReleaseInfo releaseInfo = { XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
	if(XR_FAILED(xrWaitSwapchainImage(g.debugSwapchain, &waitInfo))){
		xrReleaseSwapchainImage(g.debugSwapchain, &releaseInfo);
		return;
	}

	VkCommandBufferBeginInfo begin = {};
	begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	vkResetCommandBuffer(g.debugCommand, 0);
	vkBeginCommandBuffer(g.debugCommand, &begin);

	VkImageMemoryBarrier barrier = {};
	barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.image = g.debugImages[imageIndex];
	barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	barrier.subresourceRange.levelCount = 1;
	barrier.subresourceRange.layerCount = 1;
	barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	vkCmdPipelineBarrier(g.debugCommand, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
	                     VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr,
	                     0, nullptr, 1, &barrier);

	VkBufferImageCopy region = {};
	region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	region.imageSubresource.layerCount = 1;
	region.imageExtent.width = (uint32_t)g.debugContentWidth;
	region.imageExtent.height = (uint32_t)g.debugContentHeight;
	region.imageExtent.depth = 1;
	vkCmdCopyBufferToImage(g.debugCommand, g.debugStaging,
	                       g.debugImages[imageIndex],
	                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

	barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
	vkCmdPipelineBarrier(g.debugCommand, VK_PIPELINE_STAGE_TRANSFER_BIT,
	                     VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr,
	                     0, nullptr, 1, &barrier);

	vkEndCommandBuffer(g.debugCommand);
	VkSubmitInfo submit = {};
	submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	submit.commandBufferCount = 1;
	submit.pCommandBuffers = &g.debugCommand;
	vkResetFences(g.device, 1, &g.debugFence);
	const VkResult submitted =
		vkQueueSubmit(g.queue, 1, &submit, g.debugFence);
	g.debugSubmissionPending = submitted == VK_SUCCESS;
	if(submitted != VK_SUCCESS)
		LOGE("debug overlay submit failed: %d", (int)submitted);

	xrReleaseSwapchainImage(g.debugSwapchain, &releaseInfo);
}

void
setFrameRenderer(FrameRenderer renderer)
{
	g.frameRenderer = renderer;
}

void
setTheaterMode(bool enabled)
{
	g.theaterMode = enabled;
	if(!enabled){
		g.theaterAnchorValid = false;
		g.theaterSpace = XR_NULL_HANDLE;
	}
}

void
getInput(ControllerInput *out)
{
	if(out != nullptr)
		*out = g.input;
}

void
setPreferredDisplayRefreshRate(float hz)
{
	if(hz < 60.0f || hz > 144.0f ||
	   fabsf(hz - g.targetRefreshRateHz) < 0.5f)
		return;
	g.targetRefreshRateHz = hz;
	// Re-arm the retry pump in renderFrame; it re-requests on the next
	// focused frame and keeps retrying until the display confirms.
	g.refreshRateRetryCount = 0;
	g.nextRefreshRateRetryTime = 0;
	LOGI("display refresh target set to %.1f Hz", hz);
}

void
setPerformanceMode(int mode)
{
	if(mode < PERFORMANCE_MODE_AUTO || mode > PERFORMANCE_MODE_BOOST){
		LOGW("invalid OpenXR performance mode %d; using Auto", mode);
		mode = PERFORMANCE_MODE_AUTO;
	}
	if(mode == PERFORMANCE_MODE_BOOST && g.boostThermallyBlocked){
		LOGW("OpenXR CPU Boost request rejected: thermally blocked until restart");
		return;
	}
	if(mode == PERFORMANCE_MODE_BOOST &&
	   g.requestedPerformanceMode != PERFORMANCE_MODE_BOOST)
		g.boostReturnMode =
			g.requestedPerformanceMode == PERFORMANCE_MODE_SUSTAINED_HIGH ?
				PERFORMANCE_MODE_SUSTAINED_HIGH : PERFORMANCE_MODE_AUTO;
	const bool changed = g.requestedPerformanceMode != mode;
	g.requestedPerformanceMode = mode;
	if(changed)
		LOGI("OpenXR performance mode requested: %s",
		     performanceModeName(mode));
	// Safe before create/session startup: the value remains pending and the
	// READY/FOCUSED event paths apply it once the session is usable.
	if(g.session != XR_NULL_HANDLE && g.running)
		applyPerformanceMode(false);
}

int
getPerformanceMode(void)
{
	return g.requestedPerformanceMode;
}

void
setGpuPerformanceMode(int mode)
{
	if(mode < PERFORMANCE_MODE_AUTO || mode > PERFORMANCE_MODE_BOOST){
		LOGW("invalid OpenXR GPU performance mode %d; using Sustained High", mode);
		mode = PERFORMANCE_MODE_SUSTAINED_HIGH;
	}
	const bool changed = g.requestedGpuPerformanceMode != mode;
	g.requestedGpuPerformanceMode = mode;
	if(changed)
		LOGI("OpenXR GPU performance mode requested: %s",
		     performanceModeName(mode));
	if(g.session != XR_NULL_HANDLE && g.running)
		applyGpuPerformanceMode(false);
}

int
getGpuPerformanceMode(void)
{
	return g.requestedGpuPerformanceMode;
}

int
getActiveGpuPerformanceMode(void)
{
	return g.activeGpuPerformanceMode;
}

bool
isPerformanceModeSupported(void)
{
	return g.hasPerformanceSettingsExt && g.setPerformanceLevel != nullptr;
}

bool
isPerformanceBoostBlocked(void)
{
	return g.boostThermallyBlocked;
}

int
getActivePerformanceMode(void)
{
	return g.activePerformanceMode;
}

void
triggerHaptic(int hand, float amplitude, float frequencyHz, float durationMs)
{
	if(hand < 0 || hand > 1 || g.session == XR_NULL_HANDLE ||
	   g.hapticAction == XR_NULL_HANDLE ||
	   g.sessionState != XR_SESSION_STATE_FOCUSED)
		return;
	XrHapticVibration vibration = { XR_TYPE_HAPTIC_VIBRATION };
	vibration.amplitude = amplitude < 0.f ? 0.f : amplitude > 1.f ? 1.f : amplitude;
	vibration.frequency = frequencyHz;
	vibration.duration = (XrDuration)(durationMs * 1000000.0f);
	XrHapticActionInfo info = { XR_TYPE_HAPTIC_ACTION_INFO };
	info.action = g.hapticAction;
	info.subactionPath = g.handPath[hand];
	xrApplyHapticFeedback(g.session, &info,
	                      (const XrHapticBaseHeader *)&vibration);
}

bool
pollEvents(void)
{
	XrEventDataBuffer event;
	for(;;){
		event = { XR_TYPE_EVENT_DATA_BUFFER };
		if(xrPollEvent(g.instance, &event) != XR_SUCCESS)
			break;

		switch(event.type){
		case XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED: {
			const XrEventDataSessionStateChanged &changed =
				*(const XrEventDataSessionStateChanged *)&event;
			g.sessionState = changed.state;
			LOGI("session state -> %d", (int)g.sessionState);

			if(g.sessionState == XR_SESSION_STATE_READY){
				XrSessionBeginInfo beginInfo = { XR_TYPE_SESSION_BEGIN_INFO };
				beginInfo.primaryViewConfigurationType =
					XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
				if(XR_SUCCEEDED(xrBeginSession(g.session, &beginInfo))){
					g.running = true;
					g.refreshRateReadyForFrames = !g.hasRefreshRateExt;
					applyAndroidThreadSettings("session READY");
					g.refreshRateRequestAttempted = false;
					g.refreshRateRetryCount = 0;
					g.nextRefreshRateRetryTime = 0;
					applyPerformanceMode(true);
					applyGpuPerformanceMode(true);
				}
			}else if(g.sessionState == XR_SESSION_STATE_FOCUSED){
				applyAndroidThreadSettings("session FOCUSED");
				// Some runtimes re-evaluate clock policy as focus changes, so
				// reassert explicit hints after the session gains focus.
				applyPerformanceMode(true);
				applyGpuPerformanceMode(true);
				// Apply the stable 72 Hz target after the session owns focus.
				// This avoids frame-rate changes while the game is running.
				if(!g.refreshRateRequestAttempted){
					g.refreshRateRequestAttempted = true;
					const bool requested =
						requestPreferredDisplayRefreshRate();
					g.refreshRateReadyForFrames =
						!requested ||
						fabsf(g.currentRefreshRateHz -
						      g.targetRefreshRateHz) < 0.5f;
					if(!g.refreshRateReadyForFrames)
						LOGI("holding application layers until display "
						     "refresh settles at %.1f Hz",
						     g.targetRefreshRateHz);
					g.refreshRateRetryCount = 1;
				}
			}else if(g.sessionState == XR_SESSION_STATE_STOPPING){
				g.running = false;
				xrEndSession(g.session);
			}else if(g.sessionState == XR_SESSION_STATE_EXITING ||
			         g.sessionState == XR_SESSION_STATE_LOSS_PENDING){
				g.running = false;
				g.exitRequested = true;
			}
			break;
		}
		case XR_TYPE_EVENT_DATA_PERF_SETTINGS_EXT: {
			const XrEventDataPerfSettingsEXT &changed =
				*(const XrEventDataPerfSettingsEXT *)&event;
			if(changed.toLevel == XR_PERF_SETTINGS_NOTIF_LEVEL_NORMAL_EXT)
				LOGI("OpenXR performance notification: %s/%s %d -> %d",
				     performanceDomainName(changed.domain),
				     performanceSubDomainName(changed.subDomain),
				     (int)changed.fromLevel, (int)changed.toLevel);
			else
				LOGW("OpenXR performance warning: %s/%s %d -> %d",
				     performanceDomainName(changed.domain),
				     performanceSubDomainName(changed.subDomain),
				     (int)changed.fromLevel, (int)changed.toLevel);
			if(changed.subDomain == XR_PERF_SETTINGS_SUB_DOMAIN_THERMAL_EXT &&
			   changed.toLevel != XR_PERF_SETTINGS_NOTIF_LEVEL_NORMAL_EXT){
				g.boostThermallyBlocked = true;
				if(g.cpuBoostActive ||
				   g.requestedPerformanceMode == PERFORMANCE_MODE_BOOST)
					finishPerformanceBoost("thermal warning", true);
				else
					LOGW("OpenXR CPU Boost blocked until a new session due to thermal warning");
			}
			break;
		}
		case XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING:
			g.exitRequested = true;
			break;
		case XR_TYPE_EVENT_DATA_DISPLAY_REFRESH_RATE_CHANGED_FB: {
			const XrEventDataDisplayRefreshRateChangedFB &changed =
				*(const XrEventDataDisplayRefreshRateChangedFB *)&event;
			g.currentRefreshRateHz = changed.toDisplayRefreshRate;
			g.refreshRateReadyForFrames =
				fabsf(changed.toDisplayRefreshRate -
				      g.targetRefreshRateHz) < 0.5f;
			LOGI("display refresh changed: %.1f -> %.1f Hz",
			     changed.fromDisplayRefreshRate,
			     changed.toDisplayRefreshRate);
			if(fabsf(changed.toDisplayRefreshRate -
			         g.targetRefreshRateHz) >= 0.5f){
				g.refreshRateRetryCount = 0;
				g.nextRefreshRateRetryTime = 0;
			}
			break;
		}
		default:
			break;
		}
	}
	return !g.exitRequested;
}

bool
shouldRender(void)
{
	// Keep pumping xrWaitFrame/xrBeginFrame/xrEndFrame while a requested panel
	// refresh change is pending.  Quest does not advance the session to
	// FOCUSED or deliver the changed event until frames are pumped.
	return g.running;
}

bool
hasTrackedGameplayHeadPose(void)
{
	return g.headPoseTrackedForFrame && !g.theaterMode;
}

void
renderFrame(void)
{
	g.headPoseTrackedForFrame = false;
	if(!g.running)
		return;

	XrFrameWaitInfo waitInfo = { XR_TYPE_FRAME_WAIT_INFO };
	XrFrameState frameState = { XR_TYPE_FRAME_STATE };
	if(XR_FAILED(xrWaitFrame(g.session, &waitInfo, &frameState)))
		return;
	g.predictedDisplayTime = frameState.predictedDisplayTime;
	g.lastPredictedDisplayTimeNs = (long long)frameState.predictedDisplayTime;
	if(g.cpuBoostActive){
		if(g.boostExpiryDisplayTime == 0)
			g.boostExpiryDisplayTime = frameState.predictedDisplayTime +
				kPerformanceBoostDurationNs;
		const bool displayExpired =
			frameState.predictedDisplayTime >= g.boostExpiryDisplayTime;
		const bool monotonicExpired = g.boostExpiryMonotonicNs > 0 &&
			monotonicTimeNs() >= g.boostExpiryMonotonicNs;
		if(displayExpired || monotonicExpired)
			finishPerformanceBoost("25 second timeout", false);
	}

	// A focused Quest session can acknowledge a rate request before the display
	// has actually switched. Retry at a low rate for a bounded period, stopping
	// as soon as the runtime confirms the stable 72 Hz target.
	if(g.sessionState == XR_SESSION_STATE_FOCUSED && g.hasRefreshRateExt &&
	   g.getRefreshRate != nullptr && g.refreshRateRetryCount < 8 &&
	   (g.nextRefreshRateRetryTime == 0 ||
	    frameState.predictedDisplayTime >= g.nextRefreshRateRetryTime)){
		float current = 0.0f;
		const XrResult currentResult =
			g.getRefreshRate(g.session, &current);
		if(XR_SUCCEEDED(currentResult) &&
		   fabsf(current - g.targetRefreshRateHz) < 0.5f){
			g.currentRefreshRateHz = current;
			g.refreshRateReadyForFrames = true;
			LOGI("display refresh confirmed at %.1f Hz", current);
			g.refreshRateRetryCount = 8;
		}else{
			requestPreferredDisplayRefreshRate();
			g.refreshRateRetryCount++;
			g.nextRefreshRateRetryTime =
				frameState.predictedDisplayTime + (XrTime)1000000000;
		}
	}

	XrFrameBeginInfo beginInfo = { XR_TYPE_FRAME_BEGIN_INFO };
	if(XR_FAILED(xrBeginFrame(g.session, &beginInfo)))
		return;

	// Sampled once per frame, after the wait, so the state the game reads is
	// the freshest available for this display time.
	syncInput();

	XrCompositionLayerProjectionView projectionViews[2] = {};
	XrCompositionLayerProjection layer = { XR_TYPE_COMPOSITION_LAYER_PROJECTION };
	XrCompositionLayerQuad theaterLayer = { XR_TYPE_COMPOSITION_LAYER_QUAD };
	XrCompositionLayerQuad debugLayer = { XR_TYPE_COMPOSITION_LAYER_QUAD };
	const XrCompositionLayerBaseHeader *layers[2] = { nullptr, nullptr };
	uint32_t layerCount = 0;

	if(frameState.shouldRender && g.refreshRateReadyForFrames){
		XrViewState viewState = { XR_TYPE_VIEW_STATE };
		XrViewLocateInfo locateInfo = { XR_TYPE_VIEW_LOCATE_INFO };
		locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
		locateInfo.displayTime = frameState.predictedDisplayTime;
		locateInfo.space = g.space;

		XrView views[2] = { { XR_TYPE_VIEW }, { XR_TYPE_VIEW } };
		uint32_t viewCount = 0;
		XrResult located = xrLocateViews(g.session, &locateInfo, &viewState,
		                                 2, &viewCount, views);

		// Fall back to LOCAL when the chosen space is not reporting an
		// orientation. STAGE stops doing so without a configured play area,
		// and refusing to render then is what left the compositor with nothing
		// to show but its placeholder panel.
		XrSpace submitSpace = g.space;
		if((XR_FAILED(located) ||
		    (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) == 0) &&
		   g.localSpace != XR_NULL_HANDLE){
			locateInfo.space = g.localSpace;
			located = xrLocateViews(g.session, &locateInfo, &viewState,
			                        2, &viewCount, views);
			submitSpace = g.localSpace;
		}

		// Only orientation is required. A missing position means the runtime
		// could not place the head in the world, which is worth rendering
		// through with a stale position rather than dropping the frame.
		static XrViewStateFlags reportedFlags = ~(XrViewStateFlags)0;
		if(viewState.viewStateFlags != reportedFlags){
			reportedFlags = viewState.viewStateFlags;
			LOGI("view state flags 0x%llx", (unsigned long long)reportedFlags);
		}

		const XrViewStateFlags trackedHeadFlags =
			XR_VIEW_STATE_POSITION_VALID_BIT | XR_VIEW_STATE_ORIENTATION_VALID_BIT |
			XR_VIEW_STATE_POSITION_TRACKED_BIT | XR_VIEW_STATE_ORIENTATION_TRACKED_BIT;
		g.headPoseTrackedForFrame = XR_SUCCEEDED(located) && viewCount == 2 &&
			g.sessionState == XR_SESSION_STATE_FOCUSED &&
			(viewState.viewStateFlags & trackedHeadFlags) == trackedHeadFlags;
		if(XR_SUCCEEDED(located) &&
		   (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0 &&
		   (locateControllerPoses(submitSpace,
		                          frameState.predictedDisplayTime), true) &&
		   renderLayer(views)){

			if(g.theaterMode){
				// Latch once on entry. Only yaw is retained, exactly like the
				// desktop cinema layer, so the screen stays upright and fixed
				// in the room while the player looks around.
				if(!g.theaterAnchorValid || g.theaterSpace != submitSpace){
					XrPosef head = views[0].pose;
					head.position.x =
						(views[0].pose.position.x +
						 views[1].pose.position.x)*0.5f;
					head.position.y =
						(views[0].pose.position.y +
						 views[1].pose.position.y)*0.5f;
					head.position.z =
						(views[0].pose.position.z +
						 views[1].pose.position.z)*0.5f;
					const XrQuaternionf &q = head.orientation;
					const float fx = -(2.0f*(q.x*q.z + q.y*q.w));
					const float fz =
						-(1.0f - 2.0f*(q.x*q.x + q.y*q.y));
					const float yaw = atan2f(-fx, -fz);
					g.theaterPose = {};
					g.theaterPose.orientation.y = sinf(yaw*0.5f);
					g.theaterPose.orientation.w = cosf(yaw*0.5f);
					const float forwardX = -sinf(yaw);
					const float forwardZ = -cosf(yaw);
					g.theaterPose.position.x =
						head.position.x + forwardX*2.0f;
					g.theaterPose.position.y = head.position.y;
					g.theaterPose.position.z =
						head.position.z + forwardZ*2.0f;
					g.theaterSpace = submitSpace;
					g.theaterAnchorValid = true;
				}

				theaterLayer.space = submitSpace;
				theaterLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
				theaterLayer.subImage.swapchain = g.swapchain;
				theaterLayer.subImage.imageRect.extent = {
					(int32_t)g.renderWidth, (int32_t)g.renderHeight };
				theaterLayer.subImage.imageArrayIndex = 0;
				theaterLayer.pose = g.theaterPose;
				// Keep the complete 16:9 frame comfortably inside the Quest
				// binocular field of view. The old 3.2 m quad filled roughly
				// 77 degrees horizontally at this two-metre distance.
				theaterLayer.size.width = 2.56f;
				theaterLayer.size.height = 1.44f;
				layers[0] =
					(const XrCompositionLayerBaseHeader *)&theaterLayer;
				layerCount = 1;
			}else{
				for(int eye = 0; eye < 2; eye++){
					projectionViews[eye] = {
						XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW };
					projectionViews[eye].pose = views[eye].pose;
					projectionViews[eye].fov = views[eye].fov;
					projectionViews[eye].subImage.swapchain = g.swapchain;
					projectionViews[eye].subImage.imageRect.extent = {
						(int32_t)g.renderWidth,
						(int32_t)g.renderHeight };
					// Both eyes share one swapchain; the array index is what
					// separates them, matching the multiview layer.
					projectionViews[eye].subImage.imageArrayIndex =
						(uint32_t)eye;
				}

				layer.space = submitSpace;
				layer.viewCount = 2;
				layer.views = projectionViews;
				layers[0] =
					(const XrCompositionLayerBaseHeader *)&layer;
				layerCount = 1;
			}

			// Head-locked debug overlay: pose and size are the desktop's.
			if(g.debugVisible && g.debugSwapchain != XR_NULL_HANDLE &&
			   g.viewSpace != XR_NULL_HANDLE){
				const bool fullMenu = g.debugContentWidth > 512;
				debugLayer.layerFlags =
					XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
				debugLayer.space = g.viewSpace;
				debugLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
				debugLayer.subImage.swapchain = g.debugSwapchain;
				debugLayer.subImage.imageRect.extent = {
					(int32_t)g.debugContentWidth,
					(int32_t)g.debugContentHeight };
				debugLayer.pose.orientation.w = 1.0f;
				debugLayer.pose.position.y = fullMenu ? 0.0f : -0.24f;
				debugLayer.pose.position.z = fullMenu ? -1.65f : -1.5f;
				debugLayer.size.width = fullMenu ? 2.15f : 1.2f;
				debugLayer.size.height =
					debugLayer.size.width*
					(float)g.debugContentHeight/
					(float)g.debugContentWidth;
				layers[layerCount++] =
					(const XrCompositionLayerBaseHeader *)&debugLayer;
			}
		}
	}

	g.headPoseTrackedForFrame = false;
	// An empty frame is what makes Horizon OS drop the app back to its "still
	// running" panel, so say the first few times it happens and why, instead of
	// letting it pass silently.
	if(layerCount == 0 && g.refreshRateReadyForFrames){
		static int reportedEmpty = 0;
		if(reportedEmpty < 5){
			reportedEmpty++;
			LOGE("empty frame submitted (shouldRender=%d): the compositor will "
			     "show the placeholder panel", (int)frameState.shouldRender);
		}
	}

	XrFrameEndInfo endInfo = { XR_TYPE_FRAME_END_INFO };
	endInfo.displayTime = frameState.predictedDisplayTime;
	endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
	endInfo.layerCount = layerCount;
	endInfo.layers = layers;
	const XrResult ended = xrEndFrame(g.session, &endInfo);
	if(XR_FAILED(ended)){
		static int reportedEnd = 0;
		if(reportedEnd < 5){
			reportedEnd++;
			LOGE("xrEndFrame failed: %d", (int)ended);
		}
	}

	// Sample after submission so these counters describe the latest app frame.
	// They are consumed by the next frame's debug overlay.
	if(g.performanceMetricsEnabled &&
	   g.queryPerformanceCounter != nullptr){
		auto queryFrameTime = [&](XrPath path, float *value,
		                          bool *valid){
			*valid = false;
			if(path == XR_NULL_PATH)
				return;
			XrPerformanceMetricsCounterMETA counter = {
				XR_TYPE_PERFORMANCE_METRICS_COUNTER_META };
			if(XR_FAILED(g.queryPerformanceCounter(
				g.session, path, &counter)))
				return;
			if(counter.counterUnit !=
			   XR_PERFORMANCE_METRICS_COUNTER_UNIT_MILLISECONDS_META)
				return;
			if((counter.counterFlags &
			    XR_PERFORMANCE_METRICS_COUNTER_FLOAT_VALUE_VALID_BIT_META)
			   != 0){
				*value = counter.floatValue;
				*valid = true;
			}else if((counter.counterFlags &
			          XR_PERFORMANCE_METRICS_COUNTER_UINT_VALUE_VALID_BIT_META)
			         != 0){
				*value = (float)counter.uintValue;
				*valid = true;
			}
		};
		queryFrameTime(g.appCpuFrameTimePath,
			&g.appCpuFrameTimeMs, &g.appCpuFrameTimeValid);
		queryFrameTime(g.appGpuFrameTimePath,
			&g.appGpuFrameTimeMs, &g.appGpuFrameTimeValid);
	}
}

void
destroy(void)
{
	if(g.device != VK_NULL_HANDLE)
		vkDeviceWaitIdle(g.device);

	for(SwapchainImage &image : g.images){
		if(image.fence) vkDestroyFence(g.device, image.fence, nullptr);
		if(image.framebuffer) vkDestroyFramebuffer(g.device, image.framebuffer, nullptr);
		if(image.view) vkDestroyImageView(g.device, image.view, nullptr);
		if(image.uniformMapped)
			vkUnmapMemory(g.device, image.uniformMemory);
		if(image.uniformBuffer)
			vkDestroyBuffer(g.device, image.uniformBuffer, nullptr);
		if(image.uniformMemory)
			vkFreeMemory(g.device, image.uniformMemory, nullptr);
	}
	g.images.clear();

	if(g.vertexBuffer) vkDestroyBuffer(g.device, g.vertexBuffer, nullptr);
	if(g.vertexMemory) vkFreeMemory(g.device, g.vertexMemory, nullptr);
	if(g.indexBuffer) vkDestroyBuffer(g.device, g.indexBuffer, nullptr);
	if(g.indexMemory) vkFreeMemory(g.device, g.indexMemory, nullptr);
	if(g.depthView) vkDestroyImageView(g.device, g.depthView, nullptr);
	if(g.depthImage) vkDestroyImage(g.device, g.depthImage, nullptr);
	if(g.depthMemory) vkFreeMemory(g.device, g.depthMemory, nullptr);
	if(g.pipeline) vkDestroyPipeline(g.device, g.pipeline, nullptr);
	if(g.pipelineLayout) vkDestroyPipelineLayout(g.device, g.pipelineLayout, nullptr);
	if(g.descriptorPool) vkDestroyDescriptorPool(g.device, g.descriptorPool, nullptr);
	if(g.descriptorSetLayout)
		vkDestroyDescriptorSetLayout(g.device, g.descriptorSetLayout, nullptr);
	if(g.renderPass) vkDestroyRenderPass(g.device, g.renderPass, nullptr);
	if(g.commandPool) vkDestroyCommandPool(g.device, g.commandPool, nullptr);

	if(g.debugFence) vkDestroyFence(g.device, g.debugFence, nullptr);
	if(g.debugStagingMapped) vkUnmapMemory(g.device, g.debugStagingMemory);
	if(g.debugStaging) vkDestroyBuffer(g.device, g.debugStaging, nullptr);
	if(g.debugStagingMemory) vkFreeMemory(g.device, g.debugStagingMemory, nullptr);

	if(g.debugSwapchain) xrDestroySwapchain(g.debugSwapchain);
	if(g.swapchain) xrDestroySwapchain(g.swapchain);
	for(int hand = 0; hand < 2; hand++){
		if(g.gripSpace[hand]) xrDestroySpace(g.gripSpace[hand]);
		if(g.aimSpace[hand]) xrDestroySpace(g.aimSpace[hand]);
	}
	if(g.viewSpace) xrDestroySpace(g.viewSpace);
	if(g.localSpace) xrDestroySpace(g.localSpace);
	if(g.space) xrDestroySpace(g.space);
	if(g.actionSet) xrDestroyActionSet(g.actionSet);
	if(g.session) xrDestroySession(g.session);
	if(g.device) vkDestroyDevice(g.device, nullptr);
	if(g.vkInstance) vkDestroyInstance(g.vkInstance, nullptr);
	if(g.instance) xrDestroyInstance(g.instance);

	g = State();
}

} // namespace xrvk
