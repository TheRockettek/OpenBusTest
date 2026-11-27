#pragma once

// Runtime state for one vehicle instance: model parts, materials, textures,
// animations, scripts and sound. Internal to the app module; implementations
// are split across app/vehicle/Vehicle*.cpp by concern.

#include "app/RenderLoop.h"
#include "app/vehicle/PassengerState.h"
#include "app/vehicle/VehicleMaterialSelection.h"
#include "app/vehicle/VehicleDefinition.h"
#include "assets/ObjLoader.h"
#include "assets/ScreenshotWriter.h"
#include "assets/TextureAssetLoader.h"
#include "assets/TextureLoader.h"
#include "audio/SoundEngine.h"
#include "audio/VehicleSoundBank.h"
#include "config/BusConfigLoader.h"
#include "config/TextureAddressMode.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Variables.h"
#include "core/Viewpoint.h"
#include "input/MouseControlMapping.h"
#include "input/VehicleInputBindings.h"
#include "physics/BusConfiguration.h"
#include "physics/BusSimulation.h"
#include "physics/RoadFeatures.h"
#include "render/AssetRequestManager.h"
#include "render/BusModelLoader.h"
#include "render/CameraMath.h"
#include "render/ComputeCulling.h"
#include "render/CoreRenderer.h"
#include "render/GlCompat.h"
#include "render/InteriorLighting.h"
#include "render/MatrixMath.h"
#include "render/ModelVertex.h"
#include "render/OpenGLFunctions.h"
#include "render/RenderPrimitives.h"
#include "render/RendererReflection.h"
#include "render/map/MapRenderer.h"
#include "scripting/ScriptRuntime.h"

#ifndef GLFW_INCLUDE_NONE
#define GLFW_INCLUDE_NONE
#endif
#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <gli/gli.hpp>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using Matrix4 = openbus::rendering::Matrix4;
using RenderViewContext = openbus::rendering::ViewpointContext;

enum class VehicleRenderPass {
    All,
    Opaque,
    Transparent,
    Shadow,
};

// Names used unqualified throughout the vehicle and render-loop implementation.
using openbus::rendering::applyPose;
using AssetRequestManager = openbus::rendering::AssetRequestManager;
using openbus::rendering::drawBox;
using openbus::rendering::drawEnvironmentBatch;
using openbus::rendering::drawGround;
using openbus::rendering::drawMaterialBatch;
using openbus::rendering::drawModelBatch;
using openbus::rendering::lookAt;
using openbus::rendering::makeGroundShadowTransform;
using openbus::rendering::makeModelRootPlacement;
using openbus::rendering::modelViewMatrix;
using openbus::rendering::multiplyMatrix;
using openbus::rendering::parseEnabledFlag;
using openbus::rendering::popMatrix;
using openbus::rendering::pushMatrix;
using openbus::rendering::rotate;
using openbus::rendering::scale;
using openbus::rendering::setPerspective;
using openbus::rendering::TraceScope;
using openbus::rendering::transformLocalPoint;
using openbus::rendering::translate;
using ObjIndex = openbus::rendering::ObjIndex;
using ObjNormal = openbus::rendering::ObjNormal;
using ObjPosition = openbus::rendering::ObjPosition;
using ObjTexCoord = openbus::rendering::ObjTexCoord;
using ObjTriangle = openbus::rendering::ObjTriangle;
using ParsedObj = openbus::rendering::ParsedObj;
using Image = openbus::rendering::Image;
using CompressedDds = openbus::rendering::CompressedDds;

namespace openbus::app::vehicle {
struct DiligentVehicleBatchSourceSet;
}

using openbus::rendering::buildViewFrustum;
using openbus::rendering::identityMatrix;
using openbus::rendering::invertAffineMatrix;
using openbus::rendering::makeMeshTransform;
using openbus::rendering::multiplyMatrix4;
using openbus::rendering::poseMatrix;
using openbus::rendering::rotationMatrix;
using openbus::rendering::sphereOutsideFrustum;
using openbus::rendering::textureAddressModeToGl;
using openbus::rendering::transformPoint;
using openbus::rendering::translationMatrix;
using openbus::rendering::ViewFrustum;

struct Vehicle {
    std::uint64_t motionObjectId = openbus::rendering::allocateMotionObjectId();
    std::uint64_t diligentAssetGeneration = 1;
    std::uint64_t diligentAuxiliaryTextureGeneration = 1;

    void invalidateDiligentAsset() noexcept {
        if (++diligentAssetGeneration == 0) {
            diligentAssetGeneration = 1;
        }
    }

    void invalidateDiligentAuxiliaryTextures() noexcept {
        if (++diligentAuxiliaryTextureGeneration == 0) {
            diligentAuxiliaryTextureGeneration = 1;
        }
    }

    struct DrawProfileStats {
        struct TransparentSortBatch {
            std::string meshName;
            std::string meshIdentifier;
            std::size_t batchIndex = 0;
            std::size_t vertexCount = 0;
            std::uint64_t misses = 0;
            std::uint64_t trianglesSorted = 0;
        };

        std::uint64_t transparentSortCacheHits = 0;
        std::uint64_t transparentSortCacheMisses = 0;
        std::uint64_t transparentTrianglesSorted = 0;
        std::uint64_t indirectPrepareCalls = 0;
        std::uint64_t indirectItems = 0;
        std::uint64_t indirectDispatches = 0;
        std::uint64_t indirectDispatchFailures = 0;
        std::uint64_t indirectEmptyCandidateSkips = 0;
        std::uint64_t indirectCandidateParts = 0;
        std::uint64_t indirectRejectedForStateOrView = 0;
        std::uint64_t indirectRejectedByFrustum = 0;
        std::uint64_t indirectRejectedByLod = 0;
        std::uint64_t indirectRejectedByProjectedSize = 0;
        std::uint64_t indirectEligibleParts = 0;
        std::uint64_t indirectEmptyResultPreparations = 0;
        std::vector<TransparentSortBatch> topTransparentSortBatches;
    };

    ModelLoadingPolicy loadingPolicy;
    enum class DeferredTrafficInitializationStep {
        Waiting,
        Progressed,
        Complete,
    };
    using TextureRequest = AssetRequestManager::TextureRequest;
    using TextureCacheEntry = AssetRequestManager::TextureCacheEntry;

    struct ObjRequest {
        std::shared_future<std::shared_ptr<openbus::rendering::ParsedObj>> future;
    };

    using MaterialState = openbus::rendering::BusModelMaterialState;

    struct Part : openbus::rendering::BusModelPart {
        std::shared_ptr<ObjRequest> objRequest;
    };

    using Vertex = openbus::rendering::ModelVertex;

    struct AuxiliaryTexture {
        std::string name;
        GLuint texture = 0;
        bool loadAttempted = false;
        std::shared_ptr<TextureCacheEntry> cacheEntry;
        int width = 0;
        int height = 0;
        std::uint64_t revision = 0;
    };

    struct MaterialTextureSource {
        GLuint texture = 0;
        bool textureArray = false;
        std::size_t textureArrayLayers = 1;
        std::filesystem::path texturePath;
        std::filesystem::path textureRoot;
        std::string textureName;
        bool textureLoadAttempted = false;
        bool textureLoadStarted = false;
        std::shared_ptr<TextureRequest> textureRequest;
        std::shared_ptr<TextureCacheEntry> textureCacheEntry;
    };

    struct InteriorLightController {
        bool isNumeric = false;
        double numericValue = 0.0;
    };

    struct InteriorLightCopy {
        std::string id;
        std::size_t sourceIndex = 0;
        ModelInteriorLight light;
    };

    struct Batch {
        struct TransparentSortCacheEntry {
            std::array<double, 3> depthAxis = {};
            const std::vector<Vertex>* source = nullptr;
            std::size_t vertexCount = 0;
            GLuint indexBuffer = 0;
            bool valid = false;
        };

        struct SharedVertices {
            std::shared_ptr<std::vector<Vertex>> values = std::make_shared<std::vector<Vertex>>();

            SharedVertices& operator=(std::vector<Vertex>&& vertices) {
                values = std::make_shared<std::vector<Vertex>>(std::move(vertices));
                return *this;
            }
            std::size_t size() const {
                return values->size();
            }
            bool empty() const {
                return values->empty();
            }
            Vertex* data() {
                return values->data();
            }
            const Vertex* data() const {
                return values->data();
            }
            Vertex& operator[](std::size_t index) {
                return (*values)[index];
            }
            const Vertex& operator[](std::size_t index) const {
                return (*values)[index];
            }
            auto begin() {
                return values->begin();
            }
            auto end() {
                return values->end();
            }
            auto begin() const {
                return values->begin();
            }
            auto end() const {
                return values->end();
            }
            void reserve(std::size_t size) {
                values->reserve(size);
            }
            template <typename Iterator>
            auto insert(typename std::vector<Vertex>::iterator position, Iterator first,
                        Iterator last) {
                return values->insert(position, first, last);
            }
        };

        GLuint buffer = 0;
        bool bufferTracked = false;
        bool sharedGeometryBuffer = false;
        GLuint texture = 0;
        bool textureArray = false;
        std::size_t textureArrayLayers = 1;
        std::array<double, 3> specularColor = {};
        std::array<double, 3> emissionColor = {};
        double specularPower = 8.0;
        std::filesystem::path baseTexturePath;
        std::string baseTextureName;
        std::filesystem::path texturePath;
        std::filesystem::path textureRoot;
        std::filesystem::path sourceMeshPath;
        std::string textureName;
        std::string environmentTextureName;
        GLuint environmentTexture = 0;
        double environmentStrength = 0.0;
        bool environmentLoadAttempted = false;
        std::shared_ptr<TextureCacheEntry> environmentTextureCacheEntry;
        std::array<double, 3> color = {0.65, 0.65, 0.65};
        bool textured = false;
        bool textureAlphaOnly = false;
        GLenum textureWrapS = GL_REPEAT;
        GLenum textureWrapT = GL_REPEAT;
        TextureAddressMode textureAddressS = TextureAddressMode::Repeat;
        TextureAddressMode textureAddressT = TextureAddressMode::Repeat;
        bool hasNormals = false;
        bool textureLoadAttempted = false;
        bool textureLoadStarted = false;
        std::shared_ptr<TextureRequest> textureRequest;
        std::shared_ptr<TextureCacheEntry> textureCacheEntry;
        AuxiliaryTexture lightmap;
        AuxiliaryTexture nightmap;
        AuxiliaryTexture transmap;
        AuxiliaryTexture bumpmap;
        double bumpmapStrength = 0.0;
        std::array<int, 4> interiorLightIndexes = {-1, -1, -1, -1};
        std::string lightmapStrengthVariable;
        std::string freeTextureName;
        std::string freeTextureVariable;
        AuxiliaryTexture freeTextureAsset;
        int scriptTextureIndex = -1;
        int textTextureIndex = -1;
        std::string texcoordTransXVariable;
        std::string texcoordTransYVariable;
        GLuint freeTexture = 0;
        GLuint dynamicTexture = 0;
        int freeTextureIndex = -1;
        int freeTextureWidth = 0;
        int freeTextureHeight = 0;
        std::uint64_t freeTextureRevision = 0;
        int alphaMode = 0;
        bool noZwrite = false;
        bool noZcheck = false;
        std::string alphaScaleVariable;
        int baseTextureLayer = 0;
        int textureLayer = 0;
        SharedVertices vertices;
        std::vector<std::array<float, 4>> materialColors;
        std::vector<MaterialTextureSource> materialTextures;
        std::vector<GLuint> materialTextureIds;
        std::vector<bool> materialTextureFlips;
        std::vector<MaterialState::TextureChange> textureChanges;
        MaterialState baseMaterial;
        bool selectedMaterialItem = false;
        // Owning mesh has a [visible] gate; that gate switches its nightmap (e.g. warning lamps).
        bool visibilitySwitched = false;
        std::uint64_t materialSelectionGeneration = 0;
        std::size_t vertexCount = 0;
        std::size_t indirectSlot = std::numeric_limits<std::size_t>::max();
        std::array<TransparentSortCacheEntry, 3> transparentSortCache = {};
        std::size_t transparentSortCacheReplacementIndex = 0;
        // Lazily built local bounds of consecutive triangle groups; lets mouse picking
        // skip most triangles. Keyed by the vertex storage and its size.
        struct PickChunkBounds {
            std::array<float, 3> minimum;
            std::array<float, 3> maximum;
        };
        mutable std::vector<PickChunkBounds> pickChunkBounds;
        mutable std::vector<PickChunkBounds> pickChunkGroupBounds;
        mutable std::weak_ptr<std::vector<Vertex>> pickChunkSource;
        mutable std::size_t pickChunkVertexCount = 0;
    };

    struct DisplayPart {
        struct EnhancedLightBatch {
            std::size_t lightIndex = 0;
            std::string sourceId;
            Batch batch;
            double currentBrightness = 0.0;
            bool brightnessInitialized = false;
        };

        struct AnimationState {
            double currentAmount = 0.0;
            double targetAmount = 0.0;
            bool initialized = false;
        };

        // Geometry metadata is immutable after loading; visibility is still
        // evaluated from live variables during each draw.
        std::vector<Batch> batches;
        int viewpoint;
        int renderType = 2;
        bool fixed = false;
        bool isShadow = false;
        bool transparent;
        int lodIndex;
        std::string meshName;
        std::string visibleVariable;
        int visibleValue = 0;
        std::string meshIdentifier;
        std::string animationParent;
        std::string mouseEvent;
        int odeWheelIndex = -1;
        bool backFaceCulling = false;
        std::array<double, 3> center;
        std::array<double, 3> size;
        double radius;
        std::vector<ModelAnimation> animations;
        std::array<int, 4> interiorLightIndexes = {-1, -1, -1, -1};
        std::vector<std::size_t> enhancedLightIndexes;
        std::vector<EnhancedLightBatch> enhancedLightBatches;
        std::vector<AnimationState> animationStates;
        std::vector<int> reflectionTextureIndices;
        bool pickOccluder = false;
        mutable std::uint64_t animationCacheGeneration = 0;
        mutable Matrix4 cachedAnimationTransform = {};
        mutable std::uint64_t viewDepthCacheGeneration = 0;
        mutable double cachedViewDepth = 0.0;
        mutable double visibilityFade = 1.0;
        bool indirectEligible = false;
    };

    struct TransparentBatch {
        Batch* batch;
        DisplayPart* part;
        double depth;
        int renderType;
    };

    std::vector<DisplayPart> displayLists;
    std::vector<DisplayPart*> opaquePartsScratch;
    std::vector<TransparentBatch> noDepthOpaqueBatchesScratch;
    std::vector<TransparentBatch> transparentBatchesScratch;
    std::vector<std::size_t> indirectCandidatePartIndices;
    openbus::rendering::IndirectCullingBatch preparedIndirectBatch;
    std::vector<bool> variableVisibleParts;
    std::vector<std::size_t> visibleClickablePartIndices;
    std::vector<std::size_t> visibleOpaquePickPartIndices;
    mutable std::size_t hoveredClickablePartIndex = std::numeric_limits<std::size_t>::max();
    mutable std::size_t hoveredClickableBatchIndex = std::numeric_limits<std::size_t>::max();
    mutable std::size_t hoveredClickableTriangle = 0;
    std::unordered_set<int> visibleReflectionTextureIndices;
    std::unordered_map<int, int> reflectionRequiredSizes;
    openbus::scripting::Vehicle variables;
    std::optional<VehicleCouplingReference> rearCouplingReference;
    std::vector<VehicleControlCable> frontControlCables;
    std::vector<VehicleControlCable> rearControlCables;
    std::unique_ptr<ScriptRuntime> scripts;
    std::shared_ptr<openbus::app::vehicle::PassengerState> passengers;
    std::size_t passengerCabinSectionIndex = 0;
    SoundEngine* soundPlayback = nullptr;
    VehicleSoundBank soundBank;
    bool soundEventsEnabled = false;
    RenderViewContext soundViewContext = RenderViewContext::NonPlayer;
    std::vector<Part> pendingParts;
    std::vector<std::shared_ptr<ObjRequest>> deferredObjRequests;
    std::size_t nextDeferredPartIndex = 0;
    bool deferredInitializationStarted = false;
    std::vector<ModelInteriorLight> interiorLights;
    std::vector<InteriorLightController> interiorLightControllers;
    std::vector<InteriorLightCopy> interiorLightCopies;
    std::vector<ModelEnhancedLight> enhancedLights;
    std::vector<InteriorLightController> enhancedLightControllers;
    std::vector<ModelSpotlight> spotlights;
    std::vector<std::string> spotlightSourceIds;
    std::vector<std::size_t> spotlightCopySourceIndices;
    std::unordered_set<std::string> disabledBusLightSourceIds;
    std::unordered_map<std::string, bool> temporaryBusLightEnabled;
    struct AiSpotlightCache {
        openbus::rendering::VehicleSpotlight worldLight;
        std::array<double, 3> rootPosition = {};
        double rootYawRadians = 0.0;
        double rootPitchDegrees = std::numeric_limits<double>::quiet_NaN();
        double rootRollDegrees = std::numeric_limits<double>::quiet_NaN();
        double selection = std::numeric_limits<double>::quiet_NaN();
        double brake = std::numeric_limits<double>::quiet_NaN();
        double steering = std::numeric_limits<double>::quiet_NaN();
        double updatedAtSeconds = 0.0;
        std::uint64_t lastUpdateFrame = 0;
        std::uint64_t lastRelevantFrame = 0;
        std::uint64_t nextUpdateFrame = 0;
        bool initialized = false;
        bool selectionActive = false;
        bool active = false;
    } aiSpotlightCache;
    bool invalidSpotlightLogged = false;
    Matrix4 interiorLightRootModelView = identityMatrix();
    std::string modelCacheKey;
    std::shared_ptr<const SharedVehicleDefinition> deferredDefinition;
    std::shared_ptr<const SharedVehicleDefinition> sharedDefinition;
    AssetRequestManager* assets;
    VehiclePlacement placement;
    std::optional<VehiclePlacement> trafficRenderPlacement;
    bool followsMapTrafficRoute = false;
    bool mapTrafficRouteFinished = false;
    bool mapTrafficTileActive = true;
    double modelOffsetZ = 0.0;
    double aiDeltaHeight = 0.0;
    double trafficLengthMeters = 0.0;
    double trafficWidthMeters = 0.0;
    double trafficHeightMeters = 0.0;
    std::vector<BusAxle> trafficAxles;
    std::vector<bool> trafficAxleSteerable;
    double trafficWheelbaseMeters = 0.0;
    double trafficWheelHalfWidthMeters = 0.0;
    double textureScale = 1;
    double odometerMetres = 0.0;
    double odometerInitialKilometres = 0.0;
    std::array<double, 2> odometerPosition = {};
    bool odometerPositionInitialized = false;
    bool frustumCulling = true;
    std::vector<double> lodThresholds;
    std::unordered_map<std::string, std::string> ctcTextureReplacements;
    VehicleSetupOptions setupOptions;
    std::size_t opaqueDisplayCount = 0;
    std::uint64_t viewDepthGeneration = 0;
    // The outer visibility pass advances this once; reflection views and the main
    // view then share unchanged material selections for the rest of that frame.
    std::uint64_t materialSelectionGeneration = 1;
    bool preparedDrawListsValid = false;
    RenderViewContext preparedDrawContext = RenderViewContext::PlayerExterior;
    bool preparedDrawReflection = false;
    bool preparedDrawTransparent = false;
    bool preparedDrawIndirect = false;
    bool preparedDrawFrustumCulling = true;
    double preparedDrawMinimumObjectViewportFraction = 0.0;
    std::uint64_t preparedDrawAnimationGeneration = 0;
    std::uint64_t preparedDrawMaterialGeneration = 0;
    Matrix4 preparedDrawModelView = {};
    Matrix4 preparedDrawProjection = {};
    bool loaded = false;
    bool hasSharedGeometry = false;
    bool sharedDisplayListsCached = false;
    bool hasLoadedInitialView = false;
    bool loggedAllObjectsLoaded = false;
    bool openGLGeometryEnabled = true;
    int activeLod = -1;
    double animationTimeStep = 0.0;
    std::uint64_t animationGeneration = 1;
    std::uint64_t clickableStateRevision = 1;
    bool wheelsFromOde = false;
    std::size_t odeWheelIndexOffset = 0;
    const BusSimulation* odeSimulation = nullptr;
    BusSimulation* passengerMassSimulation = nullptr;
    std::chrono::steady_clock::time_point textureUploadStart;

    std::string resolveCtcTextureName(const std::string& textureName) const;

    void updateMaterialChange(Batch& batch, bool updateGlBuffer = true);

    float alphaScale(const Batch& batch) const;

    void updateAnimationStates();

    Matrix4 animationOriginMatrix(const ModelAnimation& animation) const;

    Matrix4 animationTransform(const ModelAnimation& animation, double amount) const;

    Matrix4 animationTransformForPart(const DisplayPart& part,
                                      std::vector<const DisplayPart*>& active) const;

    Matrix4 animationTransformForPart(const DisplayPart& part) const;

    void applyAnimations(const DisplayPart& part) const;

    void applyDrawTransform(const DisplayPart& part, const Matrix4* groundShadowTransform) const;

    std::array<double, 3> animatedPartCenter(const DisplayPart& part) const;

    static void setOneSidedFrontFaceConvention();

    void updateFrameVariables(bool isAiVehicle, double timeStep);
    void updateScripts(bool isAiVehicle);
    void attachPassengerServiceSection(Vehicle& section);
    void detachPassengerServiceSection(Vehicle& section);

    void initializePlayerSystems();

    const std::vector<int>& reflectionTextureIndicesForPart(const DisplayPart& part) const;

    void cacheReflectionTextureIndices(DisplayPart& part) const;

    void prepareVisiblePartLists(RenderViewContext context);

    void prepareFrameVisibility(RenderViewContext context, int viewportWidth, int viewportHeight,
                                double minimumObjectViewportFraction,
                                std::optional<ViewFrustum>* sharedFrustum = nullptr);
    void prepareReflectionVisibility(RenderViewContext context, int viewportWidth,
                                     int viewportHeight, double minimumObjectViewportFraction,
                                     const openbus::rendering::Matrix4& modelView,
                                     const openbus::rendering::Matrix4& projection,
                                     std::optional<ViewFrustum>* sharedFrustum = nullptr);

    bool needsReflectionTexture(std::size_t reflectionIndex) const;

    int requiredReflectionSize(std::size_t reflectionIndex) const;

    void updateSimulationVariables(const BusSimulation& simulation, double throttle,
                                   double steering, double brake);

    void updateTrafficWheelAnimations(double traveledDistanceMeters, double routeCurvaturePerMeter,
                                      double speedMetersPerSecond);

    void setOdeSimulation(const BusSimulation& simulation);
    void setPassengerMassSimulation(BusSimulation& simulation);

    bool clickablePartVisible(const DisplayPart& part, std::size_t partIndex,
                              RenderViewContext context) const;

    const DisplayPart* pickClickable(double cursorX, double cursorY, int viewportWidth,
                                     int viewportHeight, RenderViewContext context,
                                     const Batch** hitBatch = nullptr,
                                     std::size_t* hitTriangle = nullptr) const;

    const DisplayPart* pickClickable(double cursorX, double cursorY, int viewportWidth,
                                     int viewportHeight, RenderViewContext context,
                                     const openbus::rendering::Matrix4& modelView,
                                     const openbus::rendering::Matrix4& projection,
                                     const Batch** hitBatch = nullptr,
                                     std::size_t* hitTriangle = nullptr) const;

    bool hasClickableAt(double cursorX, double cursorY, int viewportWidth, int viewportHeight,
                        RenderViewContext context) const;

    bool hasVisibleClickable(RenderViewContext context) const;

    std::uint64_t clickableRevision() const;

    std::string clickableDebugDescription(const DisplayPart& part, std::size_t partIndex,
                                          RenderViewContext context) const;
    void logClickableDebugInfo(RenderViewContext context) const;

    std::string mouseEventAt(double cursorX, double cursorY, int viewportWidth, int viewportHeight,
                             RenderViewContext context) const;
    std::string mouseEventAt(double cursorX, double cursorY, int viewportWidth, int viewportHeight,
                             RenderViewContext context,
                             const openbus::rendering::Matrix4& modelView,
                             const openbus::rendering::Matrix4& projection) const;

    bool handleMouseClick(const std::string& eventName);
    void applyBusOverrides(const openbus::app::BusOverrideRecord& record);
    [[nodiscard]] std::optional<bool> busLightTemporaryOverride(const std::string& sourceId) const {
        const auto temporary = temporaryBusLightEnabled.find(sourceId);
        if (temporary == temporaryBusLightEnabled.end()) {
            return std::nullopt;
        }
        return temporary->second;
    }
    [[nodiscard]] bool busLightEnabled(const std::string& sourceId) const {
        if (const auto temporary = busLightTemporaryOverride(sourceId)) {
            return *temporary;
        }
        return !disabledBusLightSourceIds.contains(sourceId);
    }

    void joinTextureWorkers();
    DeferredTrafficInitializationStep finishDeferredTrafficInitialization();

#ifdef _WIN32
    bool comInitialized = false;
#endif

    explicit Vehicle(const std::shared_ptr<const SharedVehicleDefinition>& definition,
                     const VehiclePlacement& configuredPlacement, double configuredModelOffsetZ,
                     ModelLoadingPolicy policy, AssetRequestManager& manager,
                     SimulationState& simulationState, SoundEngine& soundEngine,
                     openbus::rendering::ViewpointContext& soundViewpoint, bool isAiVehicle,
                     bool deferTrafficInitialization = false,
                     VehicleSetupOptions selectedSetupOptions = {},
                     bool passengerServiceRequired = false, double configuredTextureScale = 1.0,
                     bool configuredFrustumCulling = true,
                     bool configuredOpenGLGeometryEnabled = true)
        : loadingPolicy(policy), variables(), soundPlayback(&soundEngine),
          modelCacheKey(definition->cacheKey + "|" + selectedSetupOptions.appearanceKey),
          sharedDefinition(definition), assets(&manager), placement(configuredPlacement),
          modelOffsetZ(configuredModelOffsetZ), setupOptions(std::move(selectedSetupOptions)),
          openGLGeometryEnabled(configuredOpenGLGeometryEnabled),
          wheelsFromOde(parseEnabledFlag(openbus::getEnvironment("OPENBUS_WHEELS_FROM_ODE"))) {
        TraceScope constructionTrace("startup", "Vehicle::Vehicle.initialize");
        textureScale = configuredTextureScale;
        frustumCulling = configuredFrustumCulling;
        if (const char* scale = openbus::getEnvironment("OPENBUS_TEXTURE_SCALE")) {
            try {
                textureScale = std::clamp(std::stod(scale), 0.25, 1.0);
            } catch (const std::exception&) {
                textureScale = 1.0;
            }
        }
        if (const char* culling = openbus::getEnvironment("OPENBUS_FRUSTUM_CULLING")) {
            frustumCulling = std::string(culling) == "1";
        }
#ifdef _WIN32
        if (!deferTrafficInitialization) {
            const HRESULT comResult = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
            comInitialized = SUCCEEDED(comResult);
        }
#endif
        VehicleConfig vehicleConfiguration = definition->vehicleConfiguration;
        rearCouplingReference = vehicleConfiguration.rearCouplingReference;
        frontControlCables = vehicleConfiguration.frontControlCables;
        rearControlCables = vehicleConfiguration.rearControlCables;
        passengers =
            openbus::app::vehicle::makePassengerState(definition, passengerServiceRequired);
        if (passengers) {
            passengers->bindSectionVehicle(0, this);
        }
        trafficAxles = vehicleConfiguration.axles;
        trafficWheelHalfWidthMeters = vehicleConfiguration.wheelHalfWidth;
        const auto axleIndexForVariable =
            [](const std::string& variable, std::string_view prefix) -> std::optional<std::size_t> {
            if (variable.rfind(prefix, 0) != 0) {
                return std::nullopt;
            }
            const std::size_t sideSeparator = variable.find('_', prefix.size());
            if (sideSeparator == std::string::npos || (variable.substr(sideSeparator + 1) != "l" &&
                                                       variable.substr(sideSeparator + 1) != "r")) {
                return std::nullopt;
            }
            std::size_t axleIndex = 0;
            const char* const begin = variable.data() + prefix.size();
            const char* const end = variable.data() + sideSeparator;
            const auto [parsedEnd, error] = std::from_chars(begin, end, axleIndex);
            if (error != std::errc{} || parsedEnd != end) {
                return std::nullopt;
            }
            return axleIndex;
        };
        std::size_t modelAxleCount = trafficAxles.size();
        for (const openbus::rendering::BusModelPart& part : definition->modelConfiguration.parts) {
            const std::optional<std::size_t> rotationAxle =
                axleIndexForVariable(part.wheelAnimation.rotationVariable, "wheel_rotation_");
            const std::optional<std::size_t> steeringAxle =
                axleIndexForVariable(part.wheelAnimation.steeringVariable, "axle_steering_");
            if (rotationAxle.has_value()) {
                modelAxleCount = std::max(modelAxleCount, *rotationAxle + 1);
            }
            if (steeringAxle.has_value()) {
                modelAxleCount = std::max(modelAxleCount, *steeringAxle + 1);
            }
        }
        const std::size_t configuredAxleCount = trafficAxles.size();
        trafficAxles.resize(modelAxleCount);
        const double fallbackWheelDiameter =
            std::clamp(vehicleConfiguration.boundingBox[2] * 0.36, 0.4, 1.1);
        const double fallbackTrackWidth = vehicleConfiguration.boundingBox[0] * 0.8;
        const double fallbackWheelbase = vehicleConfiguration.boundingBox[1] * 0.6;
        for (std::size_t axleIndex = configuredAxleCount; axleIndex < modelAxleCount; ++axleIndex) {
            BusAxle& axle = trafficAxles[axleIndex];
            axle.position =
                modelAxleCount == 1
                    ? 0.0
                    : fallbackWheelbase * (0.5 - static_cast<double>(axleIndex) /
                                                     static_cast<double>(modelAxleCount - 1));
            axle.trackWidth = fallbackTrackWidth;
            axle.maxWidth = fallbackTrackWidth;
            axle.wheelDiameter = fallbackWheelDiameter;
        }
        trafficAxleSteerable.resize(trafficAxles.size(), false);
        for (std::size_t axleIndex = 0; axleIndex < trafficAxles.size(); ++axleIndex) {
            const std::string steeringPrefix = "axle_steering_" + std::to_string(axleIndex) + "_";
            trafficAxleSteerable[axleIndex] =
                std::any_of(definition->modelConfiguration.parts.begin(),
                            definition->modelConfiguration.parts.end(),
                            [&](const openbus::rendering::BusModelPart& part) {
                                return axleIndexForVariable(part.wheelAnimation.steeringVariable,
                                                            steeringPrefix)
                                    .has_value();
                            });
        }
        if (trafficAxles.size() > 1) {
            const auto [rearAxle, frontAxle] =
                std::minmax_element(trafficAxles.begin(), trafficAxles.end(),
                                    [](const BusAxle& left, const BusAxle& right) {
                                        return left.position < right.position;
                                    });
            trafficWheelbaseMeters = frontAxle->position - rearAxle->position;
        }
        if (!std::isfinite(trafficWheelbaseMeters) || trafficWheelbaseMeters <= 0.0) {
            trafficWheelbaseMeters = vehicleConfiguration.boundingBox[1] * 0.6;
        }
        trafficLengthMeters = vehicleConfiguration.boundingBox[1] +
                              2.0 * std::abs(vehicleConfiguration.boundingBox[4]);
        trafficWidthMeters = vehicleConfiguration.boundingBox[0] +
                             2.0 * std::abs(vehicleConfiguration.boundingBox[3]);
        trafficHeightMeters = vehicleConfiguration.boundingBox[2] +
                              2.0 * std::abs(vehicleConfiguration.boundingBox[5]);
        selectRuntimeRegistration(vehicleConfiguration, configuredPlacement);
        if (setupOptions.vehicleNumber.has_value()) {
            vehicleConfiguration.selectedVehicleNumber = *setupOptions.vehicleNumber;
        }
        if (setupOptions.registration.has_value()) {
            vehicleConfiguration.selectedRegistration = *setupOptions.registration;
        }
        if (!setupOptions.depotPath.empty()) {
            variables.setString("hof_file", setupOptions.depotPath.generic_string());
            variables.setString("hof_name", setupOptions.depotName);
            variables.setString("yard", setupOptions.depotName);
        }
        odometerMetres = setupOptions.initialOdometerMetres.value_or(0.0);
        odometerInitialKilometres = vehicleConfiguration.hasOdometerInitial
                                        ? vehicleConfiguration.odometerInitialKilometres
                                        : 0.0;
        odometerMetres = std::max(0.0, odometerMetres);
        {
            TraceScope soundTrace("startup", "Vehicle::Vehicle.loadSoundBank");
            soundBank.load(soundConfigPathForVehicle(vehicleConfiguration, isAiVehicle));
            soundViewContext = isAiVehicle ? RenderViewContext::NonPlayer : soundViewpoint;
        }
        aiDeltaHeight = isAiVehicle && vehicleConfiguration.hasAiDeltaHeight
                            ? vehicleConfiguration.aiDeltaHeight
                            : 0.0;
        {
            TraceScope scriptsTrace("startup", "Vehicle::Vehicle.createScriptRuntime");
            scripts = std::make_unique<ScriptRuntime>(
                vehicleConfiguration, variables, simulationState,
                [this, &soundEngine](const std::string& name, const std::string& file,
                                     double controlValue) {
                    if (!soundEventsEnabled || mapTrafficRouteFinished ||
                        (followsMapTrafficRoute && !mapTrafficTileActive)) {
                        return;
                    }
                    if (file.empty() && !soundBank.hasTrigger(name) && name.size() > 4 &&
                        name.compare(name.size() - 4, 4, "_off") == 0) {
                        soundBank.stop(soundEngine, name.substr(0, name.size() - 4));
                    } else {
                        soundBank.trigger(soundEngine, name, file, static_cast<float>(controlValue),
                                          variables, soundViewContext);
                    }
                },
                [this](float x, float y, float z) -> std::optional<float> {
                    if (odeSimulation == nullptr) {
                        return std::nullopt;
                    }
                    const std::optional<double> height =
                        odeSimulation->heightAbovePoint(x, y, z, modelOffsetZ);
                    return height.has_value() ? std::optional<float>(static_cast<float>(*height))
                                              : std::nullopt;
                });
        }
        for (const std::string& error : scripts->errors()) {
            gameLog.Log("Lua script error: " + error);
        }
        for (const std::string& name : definition->modelNumericVariables) {
            variables.declare(name);
        }
        for (const std::string& name : definition->modelStringVariables) {
            variables.declareString(name);
        }
        openbus::app::vehicle::applyCtiVariableReplacements(
            variables, setupOptions.appearanceVariableReplacements);
        if (deferTrafficInitialization) {
            deferredDefinition = definition;
            if (!definition->modelConfiguration.textTextures.empty()) {
                std::vector<std::string> fontNames;
                for (const ModelTextTexture& textTexture :
                     definition->modelConfiguration.textTextures) {
                    const std::size_t fontIndex = textTexture.placementLabel ? 0U : 1U;
                    if (fontIndex < textTexture.values.size()) {
                        fontNames.push_back(textTexture.values[fontIndex]);
                    }
                }
                ScriptRuntime::prepareFontSearch(vehicleConfiguration.sourcePath, fontNames);
            }
            if (loadingPolicy.modelMode == AssetLoadingMode::Eager) {
                deferredObjRequests.reserve(definition->modelConfiguration.parts.size());
                for (const openbus::rendering::BusModelPart& part :
                     definition->modelConfiguration.parts) {
                    auto request = std::make_shared<ObjRequest>();
                    request->future = assets->requestObj(part.objPath, part.bundleEntry);
                    deferredObjRequests.push_back(std::move(request));
                }
            }
            return;
        }
        variables.updateEnvironment(simulationState.sharedVariables());
        {
            TraceScope definitionTrace("startup", "Vehicle::Vehicle.loadDefinition");
            load(*definition);
        }
        {
            TraceScope scriptsInitializeTrace("startup", "Vehicle::Vehicle.initializeScripts");
            scripts->initialize();
        }
        for (const std::string& error : scripts->errors()) {
            gameLog.Log("Lua initialization error: " + error);
        }
        {
            TraceScope scriptsUpdateTrace("startup", "Vehicle::Vehicle.initialScriptUpdate");
            scripts->update(false);
        }
        if (!hasSharedGeometry) {
            TraceScope spawnTrace("startup", "Vehicle::Vehicle.spawnAndCacheModels");
            spawn();
            cacheSharedDisplayLists();
        } else {
            loggedAllObjectsLoaded = true;
        }
        if (setupOptions.busOverride) {
            applyBusOverrides(*setupOptions.busOverride);
        }
        // Suppress sound callbacks caused by scripts settling initial state.
        soundEventsEnabled = true;
    }

    ~Vehicle();

    void applyInteriorLightMaterial(const Batch& batch,
                                    openbus::rendering::ModelMaterial& material) const;
    void applyPassengerInteriorLights(openbus::rendering::ModelMaterial& material) const;

    void drawBatch(Batch& batch, double alpha, bool forceUntextured = false,
                   const std::array<double, 3>* overrideColor = nullptr, int alphaModeOverride = -1,
                   bool forceDepthTest = false, GLuint transparentIndexBuffer = 0,
                   double visibilityFade = 1.0, bool forceNoDepthWrite = false);

    GLuint sortTransparentBatch(Batch& batch, const DisplayPart& part, std::size_t batchIndex);

    void draw(RenderViewContext context, VehicleRenderPass renderPass = VehicleRenderPass::All,
              const Matrix4* groundShadowTransform = nullptr,
              double minimumObjectViewportFraction = 0.0);
    static DrawProfileStats consumeDrawProfileStats();

    bool areObjectsLoaded() const;

    bool areTexturesLoaded() const;

    bool prepareDiligentTextureRequests();
    bool prepareDiligentBatchSources(openbus::app::vehicle::DiligentVehicleBatchSourceSet& sources);

    bool isCaptureReady() const;

    static std::mutex& sharedDisplayCacheMutex();

    static std::unordered_map<std::string, std::vector<DisplayPart>>& sharedDisplayCache();

    bool loadSharedDisplayLists();

    void cacheSharedDisplayLists();

    static void clearSharedDisplayCache();

    void spawn();

    void ensureLoaded(RenderViewContext context, double viewDistance,
                      std::chrono::steady_clock::time_point frameDeadline);

  private:
    friend struct VehicleTextureLookupProbe;

    static std::string trim(const std::string& value);

    static std::string lower(std::string value);

    static double parseDouble(const std::string& value, double fallback);

    GLuint uploadTexture(const std::filesystem::path& path, const Image& image);

    GLuint uploadCompressedTexture(const std::filesystem::path& path, const gli::texture& image,
                                   bool& textureArray, std::size_t& textureArrayLayers);

    GLuint uploadCompressedDds(const std::filesystem::path& path, const CompressedDds& image);

    bool uploadTextureCacheEntry(const std::shared_ptr<TextureCacheEntry>& entry);

    static std::filesystem::path findTexture(const std::filesystem::path& root,
                                             const std::string& name);

    std::shared_ptr<TextureCacheEntry> textureEntry(Batch& batch);

    void ensureAuxiliaryTexture(Batch& batch, AuxiliaryTexture& auxiliary);

    void updateFreeTexture(Batch& batch);

    void uploadDynamicTexture(const ScriptRuntime::ScriptTextureSnapshot& snapshot, GLuint& texture,
                              int& width, int& height, std::uint64_t& revision, GLenum wrapS,
                              GLenum wrapT);

    void startTextureRequest(const std::shared_ptr<TextureCacheEntry>& entry);

    void ensureTexture(Batch& batch, bool visible = true);

    void ensureMaterialTexture(MaterialTextureSource& source, bool visible = true);

    void ensureEnvironmentTexture(Batch& batch, bool visible = true);

    void drawEnvironmentMap(Batch& batch, double alpha);

    void drawEnhancedLights(DisplayPart& part);

    void preloadTextures();

    void finishSpawn();

    std::shared_future<std::shared_ptr<ParsedObj>>
    parsedObjFuture(const std::filesystem::path& path, const std::string& bundleEntry = {});

    void loadObj(const Part& part, const std::shared_ptr<ParsedObj>& parsed);

    int lodForDistance(double distance) const;

    void rebuildDisplayOrder();

    void load(const SharedVehicleDefinition& definition);
};
