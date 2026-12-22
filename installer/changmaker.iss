; ChangMaker (ช่างเมกเกอร์) Windows installer: toys and household goods - Inno Setup 6.3 or newer
; Built by the GitHub Actions workflow:
;   iscc /DAppVersion=0.1.0 /DSourceDir=<folder with changmaker.exe and its DLLs> /DOutputDir=<out> changmaker.iss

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
AppId={{8C1F3B52-6E0D-4B7A-9F2E-3D5A7C9B1E64}
AppName=ChangMaker
AppVersion={#AppVersion}
AppVerName=ChangMaker {#AppVersion}
AppPublisher=ChangCAD
DefaultDirName={autopf}\ChangMaker
DefaultGroupName=ChangMaker
DisableProgramGroupPage=yes
UninstallDisplayIcon={app}\changmaker.exe
UninstallDisplayName=ChangMaker {#AppVersion}
SetupIconFile=..\resources\maker.ico
OutputDir={#OutputDir}
OutputBaseFilename=ChangMaker-{#AppVersion}-Setup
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
Name: "assoc"; Description: "Open .ccad files with ChangMaker"; GroupDescription: "File types:"; Flags: unchecked

[Files]
Source: "{#SourceDir}\*"; Excludes: "changcad.exe"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{autoprograms}\ChangMaker (ช่างเมกเกอร์)"; Filename: "{app}\changmaker.exe"
Name: "{autodesktop}\ChangMaker (ช่างเมกเกอร์)"; Filename: "{app}\changmaker.exe"; Tasks: desktopicon

[Registry]
Root: HKA; Subkey: "Software\Classes\.ccad\OpenWithProgids"; ValueType: string; ValueName: "ChangMaker.Document"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.ccad"; ValueType: string; ValueName: ""; ValueData: "ChangMaker.Document"; Flags: uninsdeletevalue; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ChangMaker.Document"; ValueType: string; ValueName: ""; ValueData: "ChangMaker model"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\ChangMaker.Document\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\changmaker.exe,0"
Root: HKA; Subkey: "Software\Classes\ChangMaker.Document\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\changmaker.exe"" ""%1"""
Root: HKA; Subkey: "Software\Classes\Applications\changmaker.exe\SupportedTypes"; ValueType: string; ValueName: ".ccad"; ValueData: ""; Flags: uninsdeletekey

[Run]
Filename: "{app}\changmaker.exe"; Description: "{cm:LaunchProgram,ChangMaker}"; Flags: nowait postinstall skipifsilent
