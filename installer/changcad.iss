; ChangCAD (ช่างแคด) Windows installer: architecture, aluminium, sheet work, mechanical - Inno Setup 6.3 or newer
; Built by the GitHub Actions workflow:
;   iscc /DAppVersion=0.1.0 /DSourceDir=<folder with changcad.exe and its DLLs> /DOutputDir=<out> changcad.iss

#ifndef AppVersion
  #define AppVersion "0.1.0"
#endif
#ifndef SourceDir
  #define SourceDir "..\dist"
#endif
#ifndef OutputDir
  #define OutputDir "..\out"
#endif

[Setup]
AppId={{25E85248-9FA0-47A7-9515-EF9D289A2D91}
AppName=ChangCAD
AppVersion={#AppVersion}
AppVerName=ChangCAD {#AppVersion}
AppPublisher=ChangCAD
DefaultDirName={autopf}\ChangCAD
DefaultGroupName=ChangCAD
DisableProgramGroupPage=yes
UninstallDisplayIcon={app}\changcad.exe
UninstallDisplayName=ChangCAD {#AppVersion}
SetupIconFile=..\resources\app.ico
OutputDir={#OutputDir}
OutputBaseFilename=ChangCAD-{#AppVersion}-Setup
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
; install for all users (needs admin) or only for the current user, chosen in the first page
PrivilegesRequired=admin
PrivilegesRequiredOverridesAllowed=dialog
ChangesAssociations=yes
MinVersion=10.0

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"
Name: "assoc"; Description: "Open .ccad files with ChangCAD"; GroupDescription: "File types:"

[Files]
Source: "{#SourceDir}\*"; Excludes: "changmaker.exe"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{autoprograms}\ChangCAD (ช่างแคด)"; Filename: "{app}\changcad.exe"
Name: "{autodesktop}\ChangCAD (ช่างแคด)"; Filename: "{app}\changcad.exe"; Tasks: desktopicon

[Registry]
Root: HKA; Subkey: "Software\Classes\.ccad"; ValueType: string; ValueName: ""; ValueData: "ChangCAD.Document"; Flags: uninsdeletevalue; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\.ccad\OpenWithProgids"; ValueType: string; ValueName: "ChangCAD.Document"; ValueData: ""; Flags: uninsdeletevalue; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ChangCAD.Document"; ValueType: string; ValueName: ""; ValueData: "ChangCAD model"; Flags: uninsdeletekey; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ChangCAD.Document\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\changcad.exe,0"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ChangCAD.Document\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\changcad.exe"" ""%1"""; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\Applications\changcad.exe\SupportedTypes"; ValueType: string; ValueName: ".ccad"; ValueData: ""; Flags: uninsdeletekey

[Run]
Filename: "{app}\changcad.exe"; Description: "{cm:LaunchProgram,ChangCAD}"; Flags: nowait postinstall skipifsilent
