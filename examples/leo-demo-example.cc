// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
// Author: Thiago Miyazaki <miyathiago@gmail.com> <t.miyazaki@unesp.br>

#include "math.h"

#include "ns3/bulk-send-application.h"
#include "ns3/bulk-send-helper.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geographic-positions.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-orbit-node-helper.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-module.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/udp-client-server-helper.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("LeoNrExample");

Vector groundNodePosGEO;
Vector groundNodePosECEF;

void
UpdateAntennaOrientation(Ptr<Node> node, Ptr<UniformPlanarArray> satelliteNodeAntenna, Time period)
{
    auto mobility = node->GetObject<MobilityModel>();
    const auto satelliteNodePositionECEF = mobility->GetPosition();

    // convert from ECEF (x, y, z) to Geodetic/Geographic (lon/lat/alt)
    const Vector satelliteNodePositionGEO =
        GeographicPositions::CartesianToGeographicCoordinates(satelliteNodePositionECEF,
                                                              GeographicPositions::SPHERE);

    // makes translation (origin == sat node) and converts to ENU
    const Vector translatedENU =
        GeographicPositions::GeographicToTopocentricCoordinates(groundNodePosGEO,
                                                                satelliteNodePositionGEO,
                                                                GeographicPositions::SPHERE);

    // provide target point in ENU
    const Angles angles(translatedENU);

    // set antenna angles
    satelliteNodeAntenna->SetAlpha(angles.GetAzimuth());
    satelliteNodeAntenna->SetBeta(angles.GetInclination());

    // schedules itself again after a certain period
    Simulator::Schedule(period, &UpdateAntennaOrientation, node, satelliteNodeAntenna, period);
}

Vector
GeneratePoint(const Vector& nodePosECEF, const double azimuth, const double inclination)
{
    // convert node position vector from ECEF (x, y, z) to GEO (Geodesic/Geographic : lon/lat/alt)
    const Vector nodePosGEO =
        GeographicPositions::CartesianToGeographicCoordinates(nodePosECEF,
                                                              GeographicPositions::SPHERE);

    // in the plot, this is the magnitude of the vector that represent the antenna orientation
    // leaving the node and reaching the ground station
    const double orientationVectorLength = (groundNodePosECEF - nodePosECEF).GetLength();

    // pre-calculate sin(inclination)
    double s = std::sin(inclination);

    // newly generated point
    const Vector newPointUnitVectorInTopo(s * std::cos(azimuth),
                                          s * std::sin(azimuth),
                                          std::cos(inclination));

    // apply magnitude to the unit vector
    const Vector newPointWithMagnitudeTopo = newPointUnitVectorInTopo * orientationVectorLength;

    // convert from Topocentric/ENU to Geographic (2nd arg. must be in GEO)
    const Vector newPointWithMagnitudeGEO =
        GeographicPositions::TopocentricToGeographicCoordinates(newPointWithMagnitudeTopo,
                                                                nodePosGEO,
                                                                GeographicPositions::SPHERE);

    // convert from Geographic to Cartesian - the plot uses cartesian coordinates.
    const Vector newPointWithMagnitudeECEF =
        GeographicPositions::GeographicToCartesianCoordinates(newPointWithMagnitudeGEO.x,
                                                              newPointWithMagnitudeGEO.y,
                                                              newPointWithMagnitudeGEO.z,
                                                              GeographicPositions::SPHERE);

    return newPointWithMagnitudeECEF;
}

void
CourseChange(Ptr<const MobilityModel> mob)
{
    const Vector pos = mob->GetPosition();
    Ptr<const Node> node = mob->GetObject<Node>();
    Ptr<UniformPlanarArray> ant = node->GetObject<UniformPlanarArray>();
    const Vector newP = GeneratePoint(pos, ant->GetAlpha(), ant->GetBeta());

    std::cout << Simulator::Now() << ":" << node->GetId() << ":" << pos.x << ":" << pos.y << ":"
              << pos.z << ":" << newP.x << ":" << newP.y << ":" << newP.z << std::endl;
}

int
main(int argc, char* argv[])
{
    CommandLine cmd;
    std::string orbitFile;
    std::string traceFile;
    uint32_t precision = 1000; // milliseconds
    uint32_t duration = 4;     // seconds
    std::string scenario = "NTN-Rural";
    double frequencyHz = 30e9;       // operating frequency in Hz
    double bandwidthHz = 400e6;      // Hz
    double satAntennaGainDb = 38.5;  // dBi
    double vsatAntennaGainDb = 43.2; // dBi
    double groundTxPower = 33.0;     // dBm
    double satEIRP = 10;             // dBW/MHz
    cmd.AddValue("orbitFile", "CSV file with orbit parameters", orbitFile);
    cmd.AddValue("traceFile", "CSV file to store mobility trace in", traceFile);
    cmd.AddValue("precision", "Mobility model time precision in milliseconds", precision);
    cmd.AddValue("duration", "Duration of the simulation in seconds", duration);
    cmd.AddValue("scenario", "Scenario for the 3GPP Channel Model", scenario);
    cmd.AddValue("frequencyHz", "The operating frequency in Hz", frequencyHz);
    cmd.AddValue("bandwidthHz", "The bandwidth in Hz", bandwidthHz);
    cmd.AddValue("satAntennaGainDb", "Satellite Antenna (gNB) Gain in dBi", satAntennaGainDb);
    cmd.AddValue("vsatAntennaGainDb", "VSAT Antenna (UE) Gain in dBi", vsatAntennaGainDb);
    cmd.AddValue("groundTxPower", "Set Ground Node TxPowerLevel at the PHY in dBm", groundTxPower);
    cmd.AddValue("satEIRP", "Set Satellite EIRP in dBW/MHz", satEIRP);
    cmd.Parse(argc, argv);

    // sets the time precision for the mobility model, i.e. how often its position will be updated
    Config::SetDefault("ns3::LeoCircularOrbitMobilityModel::Precision",
                       TimeValue(MilliSeconds(precision)));

    LeoOrbitNodeHelper orbit(Time(MilliSeconds(precision)));

    // creates the satellite nodes and put them into a container
    NodeContainer satellites;
    if (!orbitFile.empty())
    {
        satellites = orbit.Install(orbitFile);
    }
    else
    {
        satellites = orbit.Install({LeoOrbit(1200, 30, 1, 2)});
    }

    // create node on the ground, create mobility, set position and aggregate mobility
    Ptr<Node> groundNode = CreateObject<Node>();
    Ptr<GeocentricConstantPositionMobilityModel> groundNodeMobility =
        CreateObject<GeocentricConstantPositionMobilityModel>();

    // get the first satellite instantiated and place ground node beneath it
    auto firstSatelliteMobility = satellites.Get(0)->GetObject<MobilityModel>();
    auto firstSatellitePositionGEO =
        GeographicPositions::CartesianToGeographicCoordinates(firstSatelliteMobility->GetPosition(),
                                                              GeographicPositions::SPHERE);
    groundNodeMobility->SetGeographicPosition(
        Vector(firstSatellitePositionGEO.x, firstSatellitePositionGEO.y, 0));

    // set global vars with GEO and ECEF positions for the Ground Node
    groundNodePosGEO = groundNodeMobility->GetGeographicPosition();
    groundNodePosECEF = groundNodeMobility->GetGeocentricPosition();

    groundNode->AggregateObject(groundNodeMobility);

    Ptr<NrPointToPointEpcHelper> nrEpcHelper = CreateObject<NrPointToPointEpcHelper>();
    Ptr<IdealBeamformingHelper> idealBeamformingHelper = CreateObject<IdealBeamformingHelper>();
    Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
    nrHelper->SetBeamformingHelper(idealBeamformingHelper);
    nrHelper->SetEpcHelper(nrEpcHelper);

    // Spectrum configuration. We create a single operational band and configure the scenario
    BandwidthPartInfoPtrVector allBwps;
    CcBwpCreator ccBwpCreator;
    constexpr uint8_t numCcPerBand = 1; // 1 CC per Band

    // Create the configuration for the CcBwpHelper.
    // SimpleOperationBandConf creates a single BWP per CC
    CcBwpCreator::SimpleOperationBandConf bandConf(frequencyHz, bandwidthHz, numCcPerBand);
    OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);

    // Create the channel helper
    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();

    // Set and configure the channel to the current band
    channelHelper->ConfigureFactories(
        scenario,
        "Default",
        "ThreeGpp"); // Configure the spectrum channel with the scenario
    channelHelper->AssignChannelsToBands({band});
    allBwps = CcBwpCreator::GetAllBwps({band});

    // Configure ideal beamforming method
    idealBeamformingHelper->SetAttribute("BeamformingMethod",
                                         TypeIdValue(DirectPathBeamforming::GetTypeId()));

    // Configure scheduler
    nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());

    // Antennas for the UEs
    nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
    nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
    nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(4));
    nrHelper->SetUeAntennaAttribute("AntennaElement",
                                    PointerValue(CreateObjectWithAttributes<IsotropicAntennaModel>(
                                        "Gain",
                                        DoubleValue(vsatAntennaGainDb))));

    // Antennas for the gNbs
    nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
    nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(8));
    nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(8));
    nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                     PointerValue(CreateObjectWithAttributes<IsotropicAntennaModel>(
                                         "Gain",
                                         DoubleValue(satAntennaGainDb))));

    // Install nr net devices
    NodeContainer groundNodeContainer;
    groundNodeContainer.Add(groundNode);
    NetDeviceContainer gnbNetDev = nrHelper->InstallGnbDevice(satellites, allBwps);
    NetDeviceContainer groundNodeNetDev = nrHelper->InstallUeDevice(groundNodeContainer, allBwps);

    int64_t randomStream = 1;
    randomStream += nrHelper->AssignStreams(gnbNetDev, randomStream);
    randomStream += nrHelper->AssignStreams(groundNodeNetDev, randomStream);

    // TxPower dBm = (dBW/MHz + 30) + (10 * std::log10(bandwidthHz / 1000))
    double satTxPower = (satEIRP + 30) + (10 * std::log10(bandwidthHz / 1e6));

    for (uint32_t i = 0; i < gnbNetDev.GetN(); i++)
    {
        NrHelper::GetGnbPhy(gnbNetDev.Get(i), 0)->SetTxPower(satTxPower);
    }

    NrHelper::GetUePhy(groundNodeNetDev.Get(0), 0)->SetTxPower(groundTxPower);

    // Create the internet and install the IP stack on the UEs
    // get SGW/PGW and create a single RemoteHost
    auto [remoteHost, remoteHostIpv4Address] =
        nrEpcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(10));

    InternetStackHelper internet;
    internet.Install(groundNodeContainer);

    Ipv4InterfaceContainer ueIpInterface;
    ueIpInterface = nrEpcHelper->AssignUeIpv4Address(NetDeviceContainer(groundNodeNetDev));

    // Assign IP address to UEs, and install UDP downlink applications
    uint16_t dlPort = 1234;
    ApplicationContainer clientApps;
    ApplicationContainer serverApps;

    // Server configuration
    PacketSinkHelper dlPacketSinkHelper("ns3::TcpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), dlPort));
    ApplicationContainer sinkContainer = dlPacketSinkHelper.Install(groundNode);
    serverApps.Add(sinkContainer);

    // Client configuration
    BulkSendHelper dlClientHelper("ns3::TcpSocketFactory",
                                  InetSocketAddress(ueIpInterface.GetAddress(0), dlPort));
    dlClientHelper.SetAttribute("MaxBytes", UintegerValue(15000));
    dlClientHelper.SetAttribute("SendSize", UintegerValue(1500));
    clientApps.Add(dlClientHelper.Install(remoteHost));

    // Attach UEs to the closest gNB
    nrHelper->AttachToClosestGnb(groundNodeNetDev, gnbNetDev);

    // Start server and client apps
    serverApps.Start(MilliSeconds(400));
    clientApps.Start(MilliSeconds(400));
    serverApps.Stop(Seconds(duration));
    clientApps.Stop(Seconds(duration) - MilliSeconds(200));

    // Enable the traces provided by the nr module
    nrHelper->EnableTraces();

    // Schedule UpdateAntennaOrientation events for every sat. node to update antenna orientation
    for (uint32_t i = 0; i < gnbNetDev.GetN(); i++)
    {
        auto satNetDevice = gnbNetDev.Get(i);
        auto gnbNetDevice = satNetDevice->GetObject<NrGnbNetDevice>();
        auto phy = gnbNetDevice->GetPhy(0);
        auto spectrumPhy = phy->GetSpectrumPhy();
        auto satAntenna = spectrumPhy->GetAntenna()->GetObject<UniformPlanarArray>();
        Ptr<Node> satNode = satNetDevice->GetNode();
        satNode->AggregateObject(satAntenna);
        UpdateAntennaOrientation(satNode, satAntenna, MilliSeconds(precision));
    }

    std::streambuf* coutbuf = std::cout.rdbuf();

    // Redirect cout if traceFile is specified
    std::ofstream out;
    out.open(traceFile);
    if (out.is_open())
    {
        Config::ConnectWithoutContextFailSafe("/NodeList/*/$ns3::MobilityModel/CourseChange",
                                              MakeCallback(&CourseChange));
        std::cout.rdbuf(out.rdbuf());
        std::cout << "Time:Satellite:x:y:z:x_2:y_2:z_2" << std::endl;
    }

    Simulator::Stop(Time(Seconds(duration)));
    Simulator::Run();

    out.close();
    std::cout.rdbuf(coutbuf);

    // Get amount of bytes received
    Ptr<PacketSink> serverPacketSink = serverApps.Get(0)->GetObject<PacketSink>();
    auto app = serverApps.Get(0)->GetObject<Application>();
    uint64_t receivedPackets = serverPacketSink->GetTotalRx();
    std::cout << "Received " << receivedPackets << " bytes" << std::endl;

    Simulator::Destroy();

    if (receivedPackets == 15000)
    {
        return EXIT_SUCCESS;
    }
    return EXIT_FAILURE;
}
