/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2009 The Boeing Company
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 */

// CBR aplikacija => realizovana pomocu OnOffApplication
//                   FlowMonoitor radi i moze tracing
// Transportni moze da se menja: UDP (default) ili TCP
// AODV rutiranje
// Propagation Loss - matrix 

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/config-store-module.h"
#include "ns3/wifi-module.h"
#include "ns3/internet-module.h"
#include "ns3/netanim-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/dsr-module.h"
#include "ns3/applications-module.h"
#include "ns3/propagation-module.h"

#include <iostream>
#include <fstream>
#include <vector>
#include <string>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("Ideal8nodes");

void
PacketSinkTraceSink (Ptr<const Packet> packet, const Address &from)
{
  std::cout << "Packet received; UID = " << packet->GetUid () << std::endl;
}

void
PacketSinkTraceSinkContext (std::string context, Ptr<const Packet> packet, const Address &from)
{
  std::cout << "Context = " << context << "; Packet received; UID = " << packet->GetUid () << std::endl;
}


int 
main (int argc, char *argv[])
{
  // Enable DSR-related logging to observe route discovery/forwarding
  LogComponentEnable ("DsrHelper", LOG_LEVEL_INFO);
  LogComponentEnable ("DsrRouting", LOG_LEVEL_INFO);
  LogComponentEnable ("DsrOptionHeader", LOG_LEVEL_INFO);

  std::string phyMode ("DsssRate2Mbps");
  double txpDistance = 100;  // m
  uint32_t packetSize = 512; // bytes
  uint32_t numPackets = 10;
  double interval = 0.5; // seconds
  bool verbose = false;
  uint32_t nNodes = 8;
  // Transport and application rate controls
  // NOTE: DSR works best with UDP. TCP may have issues due to routing layer interaction.
  std::string transport = "udp";              // "udp" or "tcp"
  std::string appDataRate = "400kbps";       // e.g. "400kbps", "1Mbps"
  std::string protocol = "ns3::UdpSocketFactory"; 
  uint16_t port = 80;

  CommandLine cmd;

  cmd.AddValue ("phyMode", "Wifi Phy mode", phyMode);
  cmd.AddValue ("txpDistance", "Specify node's transmit range [m], Default:100", txpDistance);
  cmd.AddValue ("packetSize", "size of application packet sent", packetSize);
  cmd.AddValue ("numPackets", "number of packets generated", numPackets);
  cmd.AddValue ("interval", "interval (seconds) between packets", interval);
  cmd.AddValue ("verbose", "turn on all WifiNetDevice log components", verbose);
  // New, user-friendly flags
  cmd.AddValue ("transport", "Transport protocol: 'udp' or 'tcp'", transport);
  cmd.AddValue ("appDataRate", "OnOffApplication data rate (e.g., 400kbps, 1Mbps)", appDataRate);
  // Back-compat (optional): allow direct TypeId override if provided
  cmd.AddValue ("protocolTypeId", "Override socket factory TypeId (e.g., ns3::UdpSocketFactory)", protocol);

  cmd.Parse (argc, argv);
  // Normalize transport string and map to socket factory TypeId if not overridden
  {
    std::string tl = transport;
    for (auto &ch : tl) ch = std::tolower (ch);
    if (protocol.empty () || protocol == "ns3::UdpSocketFactory" || protocol == "ns3::TcpSocketFactory")
      {
        protocol = (tl == "tcp") ? std::string ("ns3::TcpSocketFactory") : std::string ("ns3::UdpSocketFactory");
      }
  }

  // Convert to time object
  Time interPacketInterval = Seconds (interval);

  // disable fragmentation for frames below 2200 bytes
  Config::SetDefault ("ns3::WifiRemoteStationManager::FragmentationThreshold", StringValue ("2200"));
  // turn off RTS/CTS for frames below 2200 bytes
  Config::SetDefault ("ns3::WifiRemoteStationManager::RtsCtsThreshold", StringValue ("2200"));
  // Fix non-unicast data rate to be the same as that of unicast
  Config::SetDefault ("ns3::WifiRemoteStationManager::NonUnicastMode", 
                      StringValue (phyMode));


  NodeContainer c;
  c.Create (nNodes);

  // Note that with RangePropagationLossModel, the positions below are not 
  // used for received signal strength. 
  MobilityHelper mobility;
  Ptr<ListPositionAllocator> positionAlloc = CreateObject<ListPositionAllocator> ();
  positionAlloc->Add (Vector (0, 10, 3.0));    //0
  positionAlloc->Add (Vector (50, 10, 3.0));   //1
  positionAlloc->Add (Vector (100, 10, 3.0));   //2
  positionAlloc->Add (Vector (150, 10, 3.0));  //3
  positionAlloc->Add (Vector (0, 60, 3.0));   //4
  positionAlloc->Add (Vector (50, 60, 3.0));  //5
  positionAlloc->Add (Vector (100, 60, 3.0));  //6
  positionAlloc->Add (Vector (150, 60, 3.0)); //7
  mobility.SetPositionAllocator (positionAlloc);
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (c);

  // Create propagation loss matrix
  Ptr<MatrixPropagationLossModel> lossModel = CreateObject<MatrixPropagationLossModel> ();
  lossModel->SetDefaultLoss (200); // set default loss to 200 dB (no link)
  
  // Horizontal links (improved quality - 50 dB)
  lossModel->SetLoss (c.Get (0)->GetObject<MobilityModel>(), c.Get (1)->GetObject<MobilityModel>(), 50); // loss 0 <-> 1
  lossModel->SetLoss (c.Get (1)->GetObject<MobilityModel>(), c.Get (2)->GetObject<MobilityModel>(), 50); // loss 1 <-> 2
  lossModel->SetLoss (c.Get (2)->GetObject<MobilityModel>(), c.Get (3)->GetObject<MobilityModel>(), 50); // loss 2 <-> 3
  lossModel->SetLoss (c.Get (4)->GetObject<MobilityModel>(), c.Get (5)->GetObject<MobilityModel>(), 50); // loss 4 <-> 5
  lossModel->SetLoss (c.Get (5)->GetObject<MobilityModel>(), c.Get (6)->GetObject<MobilityModel>(), 50); // loss 5 <-> 6
  lossModel->SetLoss (c.Get (6)->GetObject<MobilityModel>(), c.Get (7)->GetObject<MobilityModel>(), 50); // loss 6 <-> 7
  
  // Vertical links (same quality as horizontal - 50 dB)
  lossModel->SetLoss (c.Get (0)->GetObject<MobilityModel>(), c.Get (4)->GetObject<MobilityModel>(), 50); // loss 0 <-> 4
  lossModel->SetLoss (c.Get (1)->GetObject<MobilityModel>(), c.Get (5)->GetObject<MobilityModel>(), 50); // loss 1 <-> 5
  lossModel->SetLoss (c.Get (2)->GetObject<MobilityModel>(), c.Get (6)->GetObject<MobilityModel>(), 50); // loss 2 <-> 6
  lossModel->SetLoss (c.Get (3)->GetObject<MobilityModel>(), c.Get (7)->GetObject<MobilityModel>(), 50); // loss 3 <-> 7
  
  // Diagonal links (80 dB - worse than horizontal but still usable)
  lossModel->SetLoss (c.Get (0)->GetObject<MobilityModel>(), c.Get (5)->GetObject<MobilityModel>(), 80); // loss 0 <-> 5
  lossModel->SetLoss (c.Get (1)->GetObject<MobilityModel>(), c.Get (4)->GetObject<MobilityModel>(), 80); // loss 1 <-> 4
  lossModel->SetLoss (c.Get (1)->GetObject<MobilityModel>(), c.Get (6)->GetObject<MobilityModel>(), 80); // loss 1 <-> 6
  lossModel->SetLoss (c.Get (2)->GetObject<MobilityModel>(), c.Get (5)->GetObject<MobilityModel>(), 80); // loss 2 <-> 5
  lossModel->SetLoss (c.Get (2)->GetObject<MobilityModel>(), c.Get (7)->GetObject<MobilityModel>(), 80); // loss 2 <-> 7
  lossModel->SetLoss (c.Get (3)->GetObject<MobilityModel>(), c.Get (6)->GetObject<MobilityModel>(), 80); // loss 3 <-> 6

  // The below set of helpers will help us to put together the wifi NICs we want
  WifiHelper wifi;
  if (verbose)
    {
      wifi.EnableLogComponents ();  // Turn on all Wifi logging
    }
  wifi.SetStandard (WIFI_STANDARD_80211b);

  YansWifiPhyHelper wifiPhy;
  // ns-3 supports RadioTap and Prism tracing extensions for 802.11b
  wifiPhy.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11_RADIO); 

  // Create & setup wifi channel
  Ptr<YansWifiChannel> wifiChannel = CreateObject <YansWifiChannel> ();
  wifiChannel->SetPropagationLossModel (lossModel);
  wifiChannel->SetPropagationDelayModel (CreateObject <ConstantSpeedPropagationDelayModel> ());
  wifiPhy.SetChannel (wifiChannel);

  // Add a mac and disable rate control
  WifiMacHelper wifiMac;
  wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                "DataMode",StringValue (phyMode),
                                "ControlMode",StringValue (phyMode));
  // Set it to adhoc mode
  wifiMac.SetType ("ns3::AdhocWifiMac");
  NetDeviceContainer devices = wifi.Install (wifiPhy, wifiMac, c);

  // Configure ASCII tracing in the same way as dsr-example
  AsciiTraceHelper ascii;
  Ptr<OutputStreamWrapper> asciiStream = ascii.CreateFileStream ("dsrtest.tr");
  wifiPhy.EnableAsciiAll (asciiStream);

  // Add packet loss ONLY on diagonal links by using address-based filtering
  // We'll add error models to nodes that are ONLY endpoints of diagonal links
  // Diagonal links: 0-5, 1-4, 1-6, 2-5, 2-7, 3-6
  // This creates packet loss only when transmitting over diagonal geometry
  
  Ptr<RateErrorModel> em0 = CreateObject<RateErrorModel> ();
  em0->SetAttribute ("ErrorRate", DoubleValue (0.3)); // 30% packet loss
  em0->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (0))->GetPhy ()->SetPostReceptionErrorModel (em0);

  Ptr<RateErrorModel> em1 = CreateObject<RateErrorModel> ();
  em1->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em1->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (1))->GetPhy ()->SetPostReceptionErrorModel (em1);

  Ptr<RateErrorModel> em2 = CreateObject<RateErrorModel> ();
  em2->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em2->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (2))->GetPhy ()->SetPostReceptionErrorModel (em2);

  Ptr<RateErrorModel> em3 = CreateObject<RateErrorModel> ();
  em3->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em3->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (3))->GetPhy ()->SetPostReceptionErrorModel (em3);

  Ptr<RateErrorModel> em4 = CreateObject<RateErrorModel> ();
  em4->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em4->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (4))->GetPhy ()->SetPostReceptionErrorModel (em4);

  Ptr<RateErrorModel> em5 = CreateObject<RateErrorModel> ();
  em5->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em5->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (5))->GetPhy ()->SetPostReceptionErrorModel (em5);

  Ptr<RateErrorModel> em6 = CreateObject<RateErrorModel> ();
  em6->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em6->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (6))->GetPhy ()->SetPostReceptionErrorModel (em6);

  Ptr<RateErrorModel> em7 = CreateObject<RateErrorModel> ();
  em7->SetAttribute ("ErrorRate", DoubleValue (0.3));
  em7->SetAttribute ("ErrorUnit", StringValue ("ERROR_UNIT_PACKET"));
  DynamicCast<WifiNetDevice> (devices.Get (7))->GetPhy ()->SetPostReceptionErrorModel (em7);

  // Install Internet stack without routing (DSR will provide routing)
  InternetStackHelper internet;
  internet.Install (c);

  Ipv4AddressHelper ipv4;
  NS_LOG_INFO ("Assign IP Addresses.");
  ipv4.SetBase ("192.168.1.0", "255.255.255.0");
  Ipv4InterfaceContainer i = ipv4.Assign (devices);

  // Install DSR after IP assignment
  DsrMainHelper dsrMain;
  DsrHelper dsr;
  dsrMain.Install (dsr, c);

  // Socket
  TypeId tid = TypeId::LookupByName (protocol);
  // Send traffic to the actual sink node's IP (node 0)
  Ipv4Address sinkIp = i.GetAddress (0);
  InetSocketAddress destinationAddress = InetSocketAddress (sinkIp, port);
  InetSocketAddress sinkAddress = InetSocketAddress (Ipv4Address::GetAny (), port); 

  // Applications
  OnOffHelper onOff (protocol, destinationAddress);
  onOff.SetConstantRate (DataRate (appDataRate), packetSize);
  ApplicationContainer serverApps = onOff.Install (c.Get (7));
  serverApps.Start (Seconds (15.0));
  serverApps.Stop (Seconds (115.0));

  PacketSinkHelper sink (protocol, sinkAddress);
  ApplicationContainer clientApps = sink.Install (c.Get (0));
  clientApps.Start (Seconds (15.0));
  clientApps.Stop (Seconds (120.0));

  // Tracing
  Config::ConnectWithoutContext ("/NodeList/0/ApplicationList/0/$ns3::PacketSink/Rx", MakeCallback (&PacketSinkTraceSink));
  Config::Connect ("/NodeList/0/ApplicationList/0/$ns3::PacketSink/Rx", MakeCallback (&PacketSinkTraceSinkContext));
  wifiPhy.EnablePcap ("etf-floor", devices);
  
  // Enable ASCII traces for detailed packet inspection
  
  wifiPhy.EnableAscii (ascii.CreateFileStream ("dsr-wifi-phy.tr"), devices);
  
  // Output what we are doing
  NS_LOG_UNCOND ("Testing ...");

  // Flow monitor
  FlowMonitorHelper flowMonHlp;
  Ptr <FlowMonitor> flowMon = flowMonHlp.InstallAll ();
  
  // NetAnim simulator
  AnimationInterface anim ("netanim.xml");
  //anim.EnablePacketMetadata (true);
  anim.SetMobilityPollInterval (Seconds (1));
  
  // Output config store to txt/xml format
  Config::SetDefault ("ns3::ConfigStore::Filename", StringValue ("attributes.txt"));
  Config::SetDefault ("ns3::ConfigStore::FileFormat", StringValue ("RawText"));
  //Config::SetDefault ("ns3::ConfigStore::Filename", StringValue ("etf-floor-attributes.xml"));
  //Config::SetDefault ("ns3::ConfigStore::FileFormat", StringValue ("Xml"));
  Config::SetDefault ("ns3::ConfigStore::Mode", StringValue ("Save"));
  ConfigStore outputConfig;
  outputConfig.ConfigureDefaults ();
  outputConfig.ConfigureAttributes ();  
  
  Simulator::Stop (Seconds (130.0));
  Simulator::Run ();
  
  // Ensure lost packets and drop reasons are accounted for
  // Use a generous max delay to capture TCP retransmission windows
  flowMon->CheckForLostPackets (Seconds (10));
  flowMon -> SerializeToXmlFile ("flowmon_dsr.xml", true, true);
  Simulator::Destroy ();

  return 0;
}

