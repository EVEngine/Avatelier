#include "atelier_studio.hpp"
#include "graphics/AmbientOcclusion.h"

namespace eve {

void AtelierStudio::surfaceQuality(graphics::Renderable3D *figure, bool high) {
  if (high && !skinShader) {
    static const std::vector<uint32_t> fragment =
#include "studio_skin.inc"
    ;
    skinShader = gfx->newMeshShaderFromSpv({}, fragment);
  }
  figure->setShader(high ? skinShader : nullptr);
  gfx->pipelineAmbientOcclusion()->setMode(high ? "gtao" : "ssao");
}

Module_IMPL(AtelierStudio, new AtelierStudio());
void AtelierStudio::expose(ssq::Table &table) {
  auto cls = table.addClass(name, AtelierStudio::create, false);
  expose(cls);
}
void AtelierStudio::expose(ssq::Class &cls) {
  cls.addFunc("motion",&AtelierStudio::motion);
  cls.addFunc("motionTitle",&AtelierStudio::motionTitle);
  cls.addFunc("hairMesh",&AtelierStudio::hairMesh);
  cls.addFunc("surfaceQuality",&AtelierStudio::surfaceQuality);
  cls.addFunc("hairShader",&AtelierStudio::hairShader);
  cls.addFunc("fiberVisible",&AtelierStudio::fiberVisible);
  cls.addFunc("hairReady",&AtelierStudio::hairReady);
  cls.addFunc("hairGenerate",&AtelierStudio::hairGenerate);
  cls.addFunc("hairPoll",&AtelierStudio::hairPoll);
  cls.addFunc("hairLatest",&AtelierStudio::hairLatest);
  cls.addFunc("garment", &AtelierStudio::garment);
  cls.addFunc("bend", &AtelierStudio::bend);
  cls.addFunc("wear", &AtelierStudio::wear);
  cls.addFunc("wornMesh", &AtelierStudio::wornMesh);
  cls.addFunc("solvePattern",&AtelierStudio::solvePattern);
  cls.addFunc("shutdownDrape",&AtelierStudio::shutdownDrape);
  cls.addFunc("solverFrame",&AtelierStudio::solverFrame);
  cls.addFunc("simulate", &AtelierStudio::simulate);
  cls.addFunc("snapshot", &AtelierStudio::snapshot);
  cls.addFunc("dressUp", &AtelierStudio::dressUp);
  cls.addFunc("trimPalette", &AtelierStudio::trimPalette);
  cls.addFunc("clearOutfit", &AtelierStudio::clearOutfit);
  cls.addFunc("setFabric", &AtelierStudio::setFabric);
  cls.addFunc("exportFabric", &AtelierStudio::exportFabric);
  cls.addFunc("atlas", &AtelierStudio::atlas);
  cls.addFunc("hasTips", &AtelierStudio::hasTips);
  cls.addFunc("brush", &AtelierStudio::brush);
  cls.addFunc("stroke", &AtelierStudio::stroke);
  cls.addFunc("flush", &AtelierStudio::flush);
  cls.addFunc("paintFile", &AtelierStudio::paintFile);
  cls.addFunc("history", &AtelierStudio::history);
  cls.addFunc("init", &AtelierStudio::init);
  cls.addFunc("input", &AtelierStudio::input);
  cls.addFunc("setValue", &AtelierStudio::set);
  cls.addFunc("getValue", &AtelierStudio::get);
  cls.addFunc("recipe", &AtelierStudio::recipe);
  cls.addFunc("capture", &AtelierStudio::capture);
  cls.addFunc("poseTexture",&AtelierStudio::poseTexture);
  cls.addFunc("viewMesh",&AtelierStudio::viewMesh);
  cls.addFunc("handMode",&AtelierStudio::handMode);
  cls.addFunc("handCamera",&AtelierStudio::handCamera);
  cls.addFunc("ikPick",&AtelierStudio::ikPick);
  cls.addFunc("axisInfo",&AtelierStudio::axisInfo);
  cls.addFunc("setAxis",&AtelierStudio::setAxis);
  cls.addFunc("ikAction",&AtelierStudio::ikAction);
  cls.addFunc("ikState",&AtelierStudio::ikState);
  cls.addFunc("ikPixel",&AtelierStudio::ikPixel);
  cls.addFunc("displayMesh",&AtelierStudio::displayMesh);
  cls.addFunc("flexElbows",&AtelierStudio::flexElbows);
  cls.addFunc("skinOptions",&AtelierStudio::skinOptions);
  cls.addFunc("skinTest",&AtelierStudio::skinTest);
  cls.addFunc("gravityEnabled",&AtelierStudio::gravityEnabled);
  cls.addFunc("toggleGravity",&AtelierStudio::toggleGravity);
  cls.addFunc("pollGravity",&AtelierStudio::pollGravity);
  cls.addFunc("gravityReply",&AtelierStudio::gravityReply);
  cls.addFunc("contactFrame",&AtelierStudio::contactFrame);
  cls.addFunc("animate",&AtelierStudio::animate);
  cls.addFunc("poseOptions",&AtelierStudio::poseOptions);
  cls.addFunc("readPose",&AtelierStudio::readPose);
  cls.addFunc("auditUI",&AtelierStudio::auditUI);
  cls.addFunc("micros",&AtelierStudio::micros);
  cls.addFunc("buildCount",&AtelierStudio::buildCount);
  cls.addFunc("stopBuilds",&AtelierStudio::stopBuilds);
  cls.addFunc("queueWear",&AtelierStudio::queueWear);
  cls.addFunc("paintMesh",&AtelierStudio::paintMesh);
  cls.addFunc("queueBuild",&AtelierStudio::queueBuild);
  cls.addFunc("pollBuild",&AtelierStudio::pollBuild);
  cls.addFunc("cancelBuild",&AtelierStudio::cancelBuild);
  cls.addFunc("previewValue",&AtelierStudio::previewValue);
  cls.addFunc("build", &AtelierStudio::build);
}
} // namespace eve

