# Research: wymuszanie formatu, gdy wymagania połączenia są wyłącznie [any]

**Temat:** BWVideoOrientationMetadataNode / BWFileCoordinatorNode i `-[BWNodeConnection resolveCommonBufferFormat]` w HakiOS alioth (iOS 27).
**Data:** 2026-12-20.
**Autor:** subagent research (bez telefonu, bez ADB, bez pushowania).
**Status:** analiza źródła na serwerze, logów i nagłówków; bez testu na telefonie.

---

## 0. W skrócie (TL;DR)

1. `+[BWVideoFormat formatByResolvingRequirements:printErrors:]` **nie patrzy na istniejący `format` końców połączenia**. Dostaje tylko tablicę obiektów wymagań i liczy ich przecięcie. Tablica złożona wyłącznie z `[any width] x [any height], [any pixel format], [any color space]` daje **NIL**, choćby output miał już konkretny format 4224x2376.
2. **Same wymiary nie wystarczą.** W v59 ustawienie `width`/`height` na wymaganiu all-any dalej dawało NIL, gdy wszystkie pozostałe wymagania też były all-any. W v63 ten sam mechanizm zadziałał, bo do wymagania dołożono `supportedPixelFormats = [420f]`. Brakującym elementem był **konkretny pixel format**, nie wymiary.
3. v63 (`396636eb`) zaczął startować sesję (running 1) przez:
   - przywrócenie połączenia `BWStillImageTimeMachineFrameCoordinatorNode -> BWStillImageCoordinatorNode`,
   - wymuszenie `input.format = output.format`, gdy output ma format (4224x2376 420f),
   - syntezę `1654x1240 420f`, gdy output nie ma formatu (`BWFileCoordinatorNode -> BWVideoOrientationMetadataNode`).
4. v64 (`695ae81d`) to na razie tylko logowanie (emitSampleBuffer, requirements przy connect), bez zmian w logice formatów. Ten raport proponuje 5 konkretnych zmian do v64.
5. Najbardziej obiecująca droga to **wpisanie wymagań do `formatRequirements` obu stron** (input/output media configuration) i ustawienie `primaryMediaProperties.resolvedFormat`, z wyborem formatu z kontekstu grafu, zamiast polegać wyłącznie na `setFormat:` i zwracaniu `YES` z pominięciem oryginalnego resolvera.

---

## 1. Źródła i zakres

Repozytorium na serwerze (tylko odczyt):

- `/home/build/work/hakios-camera-savant`, HEAD `695ae81dc23843a21e79964ca7af91cf7d7e69f6` (v64).
- v63: `396636ebad34123a41d85d4103e5e7ff531d4732` "camera: make a format when there is none to take, and connect the still image again".
- Plik: `components/camera/src/inject_capture.c` (2900 linii w HEAD).

Logi (lokalnie, Windows):

- `C:\Users\misia\AppData\Local\Temp\opencode\camera-test\logdump-camera-v57.bin` .... `v63.bin`.
- Powiązane payloady: `run27-camera-re-v63.bin` (z niego wyjęte `lib/libhakios-capture.dylib`).

Nagłówki i binarki pomocnicze:

- `C:\Users\misia\AppData\Local\Temp\opencode\ios26h\iOS26-Runtime-Headers-master\PrivateFrameworks\CMCapture.framework`:
  `BWVideoFormat.h`, `BWVideoFormatRequirements.h`, `BWFormat.h`, `BWFormatRequirements.h`, `BWNode.h`, `BWNodeConnection.h`, `BWNodeInput.h`, `BWNodeOutput.h`, `BWNodeInputMediaConfiguration.h`, `BWNodeOutputMediaConfiguration.h`, `BWNodeInputMediaProperties.h`, `BWNodeOutputMediaProperties.h`, `BWGraph.h`, `BWVideoOrientationMetadataNode.h`, `BWFileCoordinatorNode.h`, `BWStillImageTimeMachineFrameCoordinatorNode.h`, `BWStillImageCoordinatorNode.h`.
- N104 rozszerzenia plist z `system27-audio-research.apfs` (katalog `CMCapture.framework/N104`).

**Ograniczenie:** CMCapture w dyld shared cache nie został zdekompilowany w tej sesji (brak wyciągniętego pojedynczego obrazu z cache). Semantyka Apple'a jest wyprowadzona z nagłówków, logów i zaobserwowanego zachowania, a nie z disassembly. Wszędzie, gdzie to jest istotne, zaznaczam to jako wniosek, a nie potwierdzony fakt.

---

## 2. Model obiektowy BWGraph (co jest czym)

| Klasa | Rola | Istotne selektory |
|---|---|---|
| `BWGraph` | właściciel node'ów i połączeń; uruchamia rozwiązywanie formatów | `-_resolveFormats:` (`B@:^@` lub `c@:^@`), `-commitConfigurationWithID:error:` (`B@:q^@`), `-connectOutput:toInput:pipelineStage:deferredAttach:` (`B44@0:8@16@24@32B40`), ivar `_connections` |
| `BWNodeConnection` | krawędź grafu output -> input | `-output`, `-input`, `-resolveCommonBufferFormat` (`B@:`), `-_resolveCommonVideoBufferFormatForAttachedMediaKey:` (`@@:@`) |
| `BWNode` | węzeł | `-inputs`, `-outputs`, `-input`, `-output`, `-didSelectFormat:forInput:`, `-configurationWithID:updatedFormat:didBecomeLiveForInput:` |
| `BWNodeInput` | wejście węzła | `format` (r/w, `v@:@`), `formatRequirements` (r/w), `primaryMediaConfiguration`, `primaryMediaProperties`, `passthroughMode` (r/w, `v@:i`), `mediaType`, `videoFormat`, `connection` |
| `BWNodeOutput` | wyjście węzła | jak wyżej + `mediaPropertiesForAttachedMediaKey:` |
| `BWNodeInputMediaConfiguration` | konfiguracja jednego media key wejścia | `formatRequirements` (r/w), `passthroughMode` (r/w) |
| `BWNodeOutputMediaConfiguration` | konfiguracja jednego media key wyjścia | `formatRequirements` (r/w), `passthroughMode` (r/w), `indexOfInputWhichDrivesThisOutput` |
| `BWNodeInputMediaProperties` | rozwiązane wartości wejścia | `resolvedFormat` (r/w), `resolvedVideoFormat` (r/o), `liveFormat` |
| `BWNodeOutputMediaProperties` | rozwiązane wartości wyjścia | `resolvedFormat` (r/w), `resolvedVideoFormat` (r/o), `liveFormat` |
| `BWVideoFormat` | konkretny format wideo | `width`, `height`, `pixelFormat`, `cacheMode`, `colorSpaceProperties`, `memoryPoolUseAllowed`, `mediaType`, `formatDescription` |
| `BWVideoFormatRequirements` | ograniczenia dla formatu wideo | `width`, `height`, `dimensions`, `supportedPixelFormats`, `preferredPixelFormats`, `supportedColorSpaceProperties`, `supportedCacheModes`, `memoryPoolUseAllowed` |

Kluczowy wniosek z nagłówków: **`BWNodeConnection` nie ma `setFormat:`, `setResolvedFormat:` ani `setMediaProperties:`.** Format żyje na końcach połączenia:

- `-[BWNodeInput setFormat:]`, `-[BWNodeOutput setFormat:]` -- istnieją.
- `-[BWNodeInput setFormatRequirements:]`, `-[BWNodeOutput setFormatRequirements:]` -- istnieją.
- `-[BWNodeInputMediaConfiguration setFormatRequirements:]`, `-[BWNodeOutputMediaConfiguration setFormatRequirements:]` -- istnieją.
- `-[BWNodeInputMediaProperties setResolvedFormat:]`, `-[BWNodeOutputMediaProperties setResolvedFormat:]` -- istnieją.

---

## 3. Semantyka rozwiązywania formatów

Na podstawie zachowania (v57-v63) i nagłówków:

1. Dla każdego połączenia i każdego media key (PrimaryFormat oraz attached media) graf zbiera `formatRequirements` z:
   - `[output primaryMediaConfiguration]` (i konfiguracji attached media),
   - `[input primaryMediaConfiguration]` (i konfiguracji attached media),
   - ewentualnie dodatkowych wymagań samego grafu.
2. Dla wideo woła `+[BWVideoFormat formatByResolvingRequirements:printErrors:]`; dla metadanych odpowiednik metadata.
3. Resolver liczy **przecięcie** wymagań: wymiary, pixel formaty, color space, cache mode, alignment itd. **Nie konsultuje aktualnego `format` ani `resolvedFormat` końców.**
4. Jeśli wynik istnieje, graf ustawia format po obu stronach (input/output, media properties), woła `-didSelectFormat:forInput:` na węzłach i przygotowuje bufory/pule.
5. Jeśli wynik nie istnieje, `resolveCommonBufferFormat` zwraca `NO`, `_resolveFormats:` zwraca `NO` z błędem, a `commitConfigurationWithID:error:` zamienia to na błąd sesji. W logach: `-16831` z CMCapture, propagowane jako `-16401` do AVFoundation.
6. **Passthrough:** wyjście w trybie passthrough przekazuje format wejścia, które je napędza. Passthrough output bez formatu driving inputu nie ma czego rozwiązać -- stąd v62/v63 zdejmują `passthroughMode` na czas rozwiązania.

---

## 4. Co robi obecny hook (HEAD `695ae81d`)

Plik: `components/camera/src/inject_capture.c`.

### 4.1 `resolve_formats` (linie 1335-1352)

Hook `-[BWGraph _resolveFormats:]`: loguje początek, woła oryginał z lokalnym wskaźnikiem błędu, loguje wynik i błąd, przepisuje błąd do wskaźnika wołającego. Nie zmienia logiki.

### 4.2 `format_by_resolving` (linie 1377-1522)

Hook `+[BWVideoFormat formatByResolvingRequirements:printErrors:]`:

- woła oryginał;
- jeśli NIL:
  - loguje całą tablicę wymagań,
  - próbuje podmiany 1440x1080 <-> 1654x1240 na jednym z wymagań (v55),
  - jeśli wszystkie wymagania mają width 0: próbuje **podstawić requirement 0 przez `[resolving_output_format formatRequirements]`**, rozwiązać i przywrócić starą wartość,
  - próbuje ustawić width/height (z output formatu albo 1654x1240) na jednym wymaganiu, rozwiązać i przywrócić,
  - loguje wynik dla każdego wymagania po kolei ("without it ...").
- jeśli sukces: loguje (do 30 razy).

To jest miejsce, w którym brakuje **pixel formatu** przy syntezie wymagań.

### 4.3 `resolve_connection` (linie 1627-1782)

Hook `-[BWNodeConnection resolveCommonBufferFormat]`. Kolejność:

1. `output = [self output]`, `input = [self input]`, `configuration = [output primaryMediaConfiguration]`.
2. Jeśli `configuration.passthroughMode != 0`: retain konfiguracji, `setPassthroughMode:0`, log.
3. Jeśli `output.format != NULL` i `input.format == NULL`: zdejmij passthrough inputu (jeśli trzeba), `[input setFormat:output.format]`, log.
4. Ustaw globalne `resolving_output_format = output.format`, wywołaj oryginalny `resolveCommonBufferFormat`, przywróć globalne.
5. Jeśli nierozwiązane:
   - `output_format = output.format`; jeśli nil -- `[output primaryMediaProperties]` / `mediaPropertiesForAttachedMediaKey:@"PrimaryFormat"`, potem `resolvedVideoFormat`, potem `resolvedFormat`;
   - jeśli nadal nil: zrób świeży `BWVideoFormatRequirements` z width 1654, height 1240, `supportedPixelFormats = [420f]`, rozwiąż przez `+[BWVideoFormat formatByResolvingRequirements:printErrors:]`;
   - jeśli `output_format != NULL` i `input != NULL`: zdejmij passthrough inputu, `[input setFormat:output_format]`; jeśli output.format było nil, także `[output setFormat:output_format]`; `resolved = YES`;
   - w przeciwnym razie log `nothing to force`.
6. Jeśli wcześniej zdjęto passthrough: jeśli konfiguracja jest ta sama i nadal nierozwiązane -- przywróć; jeśli rozwiązane -- **zostaw 0** (log "kept off"); release konfiguracji.
7. Jeśli nadal nierozwiązane: log `connection ...: resolveCommonBufferFormat = 0`.

**Co jest dobre:** działa, gdy output ma format; v63 dzięki temu przeszedł graf.
**Co jest ryzykowne:** ustawia tylko `format`, nie `formatRequirements` ani `resolvedFormat`; nie sprawdza media type; nie przywraca passthrough po sukcesie; przy braku formatu outputu wybiera twarde 1654x1240 420f bez związku z potokiem; zwraca `YES` bez przepuszczenia przez oryginalny resolver (więc `didSelectFormat:` i pule mogą nie zostać przygotowane).

### 4.4 `resolve_connection_media` (linie 1789-1800)

Hook `-[BWNodeConnection _resolveCommonVideoBufferFormatForAttachedMediaKey:]`: tylko loguje wynik (60 razy). To jest właściwe miejsce na przyszłe wymuszanie per attached media key.

### 4.5 `connect_output` (linie 2043-2103)

Hook `-[BWGraph connectOutput:toInput:pipelineStage:deferredAttach:]`:

- jeśli `output == NULL`: tworzy nowy output na podstawie zapamiętanego preview outputu (problem thumbnail pipeline'u),
- loguje wymagania inputu (dodane w v64),
- jeśli zrobił output: woła `safelyConnectOutput:toInput:pipelineStage:deferredAttach:` i loguje wynik,
- w przeciwnym razie woła oryginał.

### 4.6 `give_media_configuration` (linie 1930-1972)

Tworzy świeżą `BWNodeOutputMediaConfiguration` dla nowego outputu: bierze `formatRequirements` z inputu (albo z source output configuration) i `passthroughMode` z source configuration, ustawia ją jako `_primaryMediaConfiguration` (przez ivar) oraz `unspecifiedAttachedMediaConfiguration`. To pokazuje, że mechanizm "requirements + passthrough" jest już używany przy budowie outputów.

---

## 5. Historia v57-v63: co się psuło i co pomagało

| Wersja | Co zmieniono | Efekt |
|---|---|---|
| v57 | brak wymuszania; dump połączenia | `STM -> SIC` pierwsze się psuje. Output STM: `4224 x 2376 (4224 x 2384), 420f, WriteCombine`; input: `format ?`, requirements all-any. `-16831` -> `-16401`, running 0. |
| v58 | przed rozwiązaniem: input.format = output.format, passthrough 0 | jedna sesja wystartowała, ale kolejne nie; problem wrócił. |
| v59 | ustawienie width/height na all-any requirement | dalej NIL, bo w tablicy nie było żadnego pixel formatu: `requirement 0 ... given 1654x1240 (all [any]): ?`. |
| v60 | requirement 0 podmieniony na `[output formatRequirements]` | pomaga, gdy output ma konkretny format; nie pomaga, gdy output format jest nil. |
| v61 | pominięcie połączenia `STM -> SIC` | `FileCoordinator -> VideoOrientationMetadata` staje się pierwszym błędem: obie strony all-any, output format nil. |
| v62 | wymuszenie input = output, gdy output ma format; STM nadal pominięty | `nothing to force` dla `FileCoordinator -> VOM`; `resolveCommonBufferFormat = 0`; `-16831`. |
| v63 | przywrócone `STM -> SIC`; synteza `1654x1240 420f`, gdy output nil; `setFormat` na obu końcach | `_resolveFormats:error: 1, error none`, `commitConfigurationWithID:5 error: 1`, `session running status 2`, `startRunning returned (running 1)`. Podgląd nadal czarny -- to osobny problem. |
| v64 HEAD | logowanie emitowanych buforów i requirements przy connect | brak zmian w logice formatów. |

---

## 6. Dowody z logów

### 6.1 v57 -- pierwsze zepsute połączenie: STM -> SIC

`logdump-camera-v57.bin`:

- linia 4153: `BWGraph -_resolveFormats:error: begins`
- linia 4179: `connection <BWNodeConnection 0x12f2b39c0> [BWStillImageTimeMachineFrameCoordinatorNode] --> [BWStillImageCoordinatorNode]: resolveCommonBufferFormat = 0`
- linia 4184: `output, key 4224 x 2376 (4224 x 2384), 420f, CacheMode = WriteCombine, MemoryPoolUseAllowed: ... resolved format 4224 x 2376 ..., format 4224 x 2376 ...`
- linia 4185: `input, key PrimaryFormat: ... requirements [any width] x [any height], [any pixel format], [any color space] ...; resolved format ? (0x0), ... format ? (0x0)`
- linia 4187: `BWGraph -_resolveFormats:error: 0, error NSOSStatusErrorDomain -16831`
- linia 4196: `the session running status 0, error -16401`

Wniosek: output ma konkretny format, input nie ma nic; resolver i tak dostaje same `[any]` z requirements i zwraca NIL.

### 6.2 v59/v62 -- wymiary bez pixel formatu

`logdump-camera-v62.bin`:

- linia 8431: `requirement 0 at 0x108838150 given 1654x1240 (all [any]): ?` -- po ustawieniu wymiarów resolver dalej nie dał formatu, bo wszystkie wymagania były all-any.
- linia 8434: `nothing to force: output format ?, input <BWNodeInput ... BWVideoOrientationMetadataNode>`
- linia 8436: `connection <BWNodeConnection 0x108839880> [BWFileCoordinatorNode] --> [BWVideoOrientationMetadataNode]: resolveCommonBufferFormat = 0`
- linia 8437: `BWGraph -_resolveFormats:error: 0, error ... -16831`

Dla porównania w tym samym logu linia 8387:

- `requirement 0 at 0x108838690 given 1654x1240 (all [any]): 1654 x 1240, 420v, MemoryPoolUseAllowed`

Tutaj wymiary wystarczyły, bo w tablicy był inny requirement z listą pixel formatów. To potwierdza: **potrzebny jest co najmniej jeden konkretny pixel format w przecięciu**.

### 6.3 v63 -- sukces po dodaniu pixel formatu i przywróceniu połączenia

`logdump-camera-v63.bin`:

- linia 5107: resolver z tablicą zawierającą `4224 x 2376 (4224 x 2384), [420f, BGRA], ...` zwraca `4224 x 2376 ..., 420f, WriteCombine`.
- linia 5115: `the input of <BWNodeConnection 0x104d63f00> [BWStillImageTimeMachineFrameCoordinatorNode] --> [BWStillImageCoordinatorNode] given the output's format 4224 x 2376 ...`
- linia 5124: `the resolution forced: input's 4224 x 2376 ... -> 4224 x 2376 ... (the output's format), passthrough 0 -> 0; YES`
- linia 5135: to samo dla `StillImageCoordinator -> StillImageBufferRouter`.
- linia 5180: `StillImageTurnstile -> StillImageScaler`, format 4224x2376.
- linia 5196: `BWPhotoEncoderNode -> Still Image Sink`, format 4224x2376.
- linie 5310-5312: `no format to take: one made (1654x1240 420f): 1654 x 1240, 420f, MemoryPoolUseAllowed`; `the resolution forced: input's ? -> 1654 x 1240 ... YES`; `the output's format set too`.
- linia 5315: `BWGraph -_resolveFormats:error: 1, error none`.
- linia 5316: `BWGraph -commitConfigurationWithID:5 error: 1, error none`.
- linia 5440: `the session running status 2, error 0`.
- linie 5598-5599: `DidStartRunning`, `AVCaptureSession -startRunning returned (running 1, application state 1)`.

### 6.4 Minimalny zestaw połączeń, które trzeba obsłużyć

Z v63 (jeden cykl; w logu są dwa takie cykle):

| # | Połączenie | Wybrany format | Uwaga |
|---|---|---|---|
| 1 | `BWStillImageTimeMachineFrameCoordinatorNode -> BWStillImageCoordinatorNode` | 4224x2376 420f | output ma format; nie pomijać |
| 2 | `BWStillImageCoordinatorNode -> BWStillImageBufferRouterNode` | 4224x2376 420f | j.w. |
| 3 | `BWStillImageBufferRouterNode -> BWPixelTransferNode (Still Image Format Converter)` | 4224x2376 420f | po ustawieniu requirements rozwiązuje się samo |
| 4 | `BWStillImageTurnstileNode -> BWStillImageScalerNode` | 4224x2376 420f | output ma format |
| 5 | `BWPhotoEncoderNode -> BWStillImageSampleBufferSinkNode` | 4224x2376 420f | output ma format |
| 6 | `BWFileCoordinatorNode -> BWVideoOrientationMetadataNode` | 1654x1240 420f (fallback) | output format nil; najlepiej wziąć format wejścia FileCoordinatora |

Wniosek: nie trzeba obsługiwać "wszystkiego". Wystarczy:
- głowa łańcucha still image (`STM -> SIC`) plus kolejne połączenia, które dziedziczą format,
- `FileCoordinator -> VOM`, gdzie output nie ma formatu.

---

## 7. Dlaczego wymagania `[any]` dają NIL

Z zachowania resolvera:

- Tablica samych `[any]` -> NIL.
- `[any]` + ustawione width/height na jednym, reszta `[any]` -> NIL (v59).
- `[any]` + width/height + `supportedPixelFormats` na jednym -> konkretny format (v63).
- `[any]` + width/height, gdy inny requirement ma listę pixel formatów -> konkretny format (v62, linia 8387).

Wniosek (wyprowadzony, nie z disassembly): przecięcie musi zawierać co najmniej jeden konkretny pixel format; wymiary mogą pochodzić z innego wymagania. Gdy wszystkie wymagania są all-any, przecięcie nie ma ani wymiarów, ani pixel formatu i resolver zwraca NIL.

Konsekwencja dla łatki: **syntetyczne wymaganie musi mieć width, height i supportedPixelFormats** (najlepiej także color space i cache mode zgodne z formatem źródłowym). Nie wystarczy `setWidth:`/`setHeight:`.

---

## 8. BWVideoOrientationMetadataNode i BWFileCoordinatorNode

### 8.1 VideoOrientationMetadata

- `BWVideoOrientationMetadataNode` ma jedno wejście wideo (`'vide'`) i jedno wyjście metadanych (`'meta'`). Nie deklaruje własnego `setFormat:`; dziedziczy mechanizm `BWNode`/`BWNodeInput`/`BWNodeOutput`.
- Jego wejście musi dostać **format wideo**, nie metadata: media type wejścia to `'vide'`, a `BWVideoFormat` ma `mediaType == 'vide'`. W logu v63 połączenie do VOM jest wideo, a wyjście VOM do QuickTime sinku jest metadanymi (`meta, mebx, mdta/com.apple.quicktime.video-orientation`).
- VOM nie potrzebuje specjalnego formatu pikseli; wystarczy poprawny format wideo zgodny z upstreamem. Format jest ustawiany przez rozwiązanie połączenia, nie przez sam węzeł.
- W normalnym grafie wymagania wejścia VOM są spełniane przez konkretne wymagania outputu FileCoordinatora. U nas output FileCoordinatora był nil, więc obie strony były all-any.

### 8.2 FileCoordinator

- Ma wiele wejść (wideo, audio, metadata) i wiele wyjść. Jego wyjście wideo powinno mieć format wejścia wideo (passthrough-like).
- Gdy `output.format` jest nil, należy wziąć format z jego wejścia wideo: `[node inputs]` -> pierwszy input o `mediaType == 'vide'` -> `format` / `primaryMediaProperties.resolvedVideoFormat`. Alternatywnie KVC `[node valueForKey:@"masterInput"]`.
- Nie należy bezwarunkowo podstawiać 4224x2376 (still image) do potoku movie file -- tam buffers są inne. v63 podstawił 1654x1240, co odpowiada ścieżce preview/movie i pozwoliło grafowi wystartować; nadal lepiej wyprowadzić to z upstreamu.

### 8.3 Czy można użyć setFormat itd.

Tak:

```objc
// bezpośrednio (selektory istnieją):
[input setFormat:format];
[output setFormat:format];
[input setFormatRequirements:requirements];
[output setFormatRequirements:requirements];
[[output primaryMediaConfiguration] setFormatRequirements:requirements];
[[input primaryMediaConfiguration] setFormatRequirements:requirements];
[[input primaryMediaProperties] setResolvedFormat:format];
[[output primaryMediaProperties] setResolvedFormat:format];

// albo KVC:
[input setValue:format forKey:@"format"];
[output setValue:format forKey:@"format"];
[input setValue:requirements forKey:@"formatRequirements"];
[output setValue:requirements forKey:@"formatRequirements"];
[output setValue:requirements forKeyPath:@"primaryMediaConfiguration.formatRequirements"];
[input setValue:format forKeyPath:@"primaryMediaProperties.resolvedFormat"];
[output setValue:format forKeyPath:@"primaryMediaProperties.resolvedFormat"];
```

Nie istnieje:

```objc
[connection setFormat:...];          // brak
[connection setResolvedFormat:...];  // brak
[connection setMediaProperties:...]; // brak
```

W nagłówku `BWNodeConnection` są tylko `output`, `input`, `pipelineStage`, `resolveCommonBufferFormat`, `_resolveCommonVideoBufferFormatForAttachedMediaKey:` i metody cyklu życia.

---

## 9. Proponowana łatka v64

### 9.1 Zmiana 1: wybieraj format z kontekstu, nie z twardego 1654x1240

Kolejność:

1. `[output format]`
2. `[[output primaryMediaProperties] resolvedVideoFormat]` / `resolvedFormat`
3. `[input format]`
4. rekurencyjnie w górę: dla każdego inputu node'a outputu -- jego `format`, a jeśli nil, to output połączenia tego inputu (z limitem głębokości, np. 8)
5. inne media key tego samego węzła: `[node outputs]` / `mediaPropertiesForAttachedMediaKey:`
6. source node grafu (np. `BWMultiStreamCameraSourceNode`) -- aktywny format wideo
7. dopiero na końcu fallback zależny od potoku:
   - still image: 4224x2376 420f,
   - preview/movie: 1654x1240 420f.

Loguj, z którego kroku wziąć format.

### 9.2 Zmiana 2: instaluj requirements i resolvedFormat, nie tylko format

Po wybraniu `format`:

```objc
static id
requirements_for_format(id format)
{
    Class R = objc_getClass("BWVideoFormatRequirements");
    id r = ((id (*)(Class, SEL))objc_msgSend)(R, sel_registerName("formatRequirements"));

    if (r == NULL) return NULL;
    ((void (*)(id, SEL, unsigned long long))objc_msgSend)(r, sel_registerName("setWidth:"),
        ((unsigned long long (*)(id, SEL))objc_msgSend)(format, sel_registerName("width")));
    ((void (*)(id, SEL, unsigned long long))objc_msgSend)(r, sel_registerName("setHeight:"),
        ((unsigned long long (*)(id, SEL))objc_msgSend)(format, sel_registerName("height")));

    unsigned pf = (unsigned)((unsigned (*)(id, SEL))objc_msgSend)(format, sel_registerName("pixelFormat"));
    id pfs = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSArray"),
        sel_registerName("arrayWithObject:"),
        ((id (*)(Class, SEL, unsigned))objc_msgSend)(objc_getClass("NSNumber"),
            sel_registerName("numberWithUnsignedInt:"), pf));
    ((void (*)(id, SEL, id))objc_msgSend)(r, sel_registerName("setSupportedPixelFormats:"), pfs);
    ((void (*)(id, SEL, id))objc_msgSend)(r, sel_registerName("setPreferredPixelFormats:"), pfs);

    int cs = (int)((int (*)(id, SEL))objc_msgSend)(format, sel_registerName("colorSpaceProperties"));
    id css = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSArray"),
        sel_registerName("arrayWithObject:"),
        ((id (*)(Class, SEL, int))objc_msgSend)(objc_getClass("NSNumber"),
            sel_registerName("numberWithInt:"), cs));
    ((void (*)(id, SEL, id))objc_msgSend)(r, sel_registerName("setSupportedColorSpaceProperties:"), css);

    unsigned cm = (unsigned)((unsigned (*)(id, SEL))objc_msgSend)(format, sel_registerName("cacheMode"));
    id cms = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSArray"),
        sel_registerName("arrayWithObject:"),
        ((id (*)(Class, SEL, unsigned))objc_msgSend)(objc_getClass("NSNumber"),
            sel_registerName("numberWithUnsignedInt:"), cm));
    ((void (*)(id, SEL, id))objc_msgSend)(r, sel_registerName("setSupportedCacheModes:"), cms);

    ((void (*)(id, SEL, bool))objc_msgSend)(r, sel_registerName("setMemoryPoolUseAllowed:"),
        ((bool (*)(id, SEL))objc_msgSend)(format, sel_registerName("memoryPoolUseAllowed")));
    return r;
}
```

Następnie:

```objc
id req = requirements_for_format(format);

if (req != NULL) {
    [input setFormatRequirements:req];
    [[input primaryMediaConfiguration] setFormatRequirements:req];
    if ([output format] == NULL) {
        [output setFormatRequirements:req];
        [[output primaryMediaConfiguration] setFormatRequirements:req];
    }
}
[input setFormat:format];
[[input primaryMediaProperties] setResolvedFormat:format];
if ([output format] == NULL) {
    [output setFormat:format];
    [[output primaryMediaProperties] setResolvedFormat:format];
}
```

To sprawia, że **następne** `formatByResolvingRequirements:` (także przy przebudowie grafu) widzi konkretne wymagania i nie trzeba znowu wymuszać.

### 9.3 Zmiana 3: guard na media type i attached media

- Wymuszaj tylko gdy `[input mediaType] == 'vide'` (albo `[req mediaType] == 'vide'`).
- Dla metadanych: nie dawaj `BWVideoFormat`; jeśli trzeba, użyj `BWMetadataFormat` z właściwym `CMFormatDescription`.
- Dla attached media użyj `_resolveCommonVideoBufferFormatForAttachedMediaKey:` i wymuszaj per key, a nie tylko `PrimaryFormat`.

### 9.4 Zmiana 4: po instalacji wołaj oryginalny resolver; przywróć passthrough

```objc
resolved = original_resolve_connection(self, selector);
if (!resolved) {
    // dopiero teraz ostateczne wymuszenie
    resolved = YES;
}
if (passthrough > 0) {
    // po sukcesie też przywróć, chyba że węzeł naprawdę wymaga 0
    [[output primaryMediaConfiguration] setPassthroughMode:passthrough];
}
```

Obecny kod zwraca `YES` natychmiast i zostawia passthrough 0. To może omijać `didSelectFormat:` i przygotowanie pul. Lepiej najpierw dać Apple'owi szansę na normalne rozwiązanie z już ustawionymi requirements.

### 9.5 Zmiana 5: instrumentacja weryfikująca

W v64 loguj:

- media type i attached media key,
- requirements przed i po instalacji,
- źródło wybranego formatu (output / properties / input / upstream / fallback),
- czy oryginalny resolver zwrócił YES po instalacji, czy musieliśmy wymusić,
- liczbę `resolveCommonBufferFormat = 0` (docelowo 0).

### 9.6 Pseudokod całego `resolve_connection`

```objc
static __thread id resolving_output;
static __thread id resolving_input;

static BOOL
resolve_connection(id self, SEL selector)
{
    id output = attribute_of(self, "output");
    id input  = attribute_of(self, "input");
    id configuration = attribute_of(output, "primaryMediaConfiguration");
    int passthrough = -1;
    BOOL resolved;

    if (configuration != NULL && responds(configuration, "passthroughMode")) {
        passthrough = get_int(configuration, "passthroughMode");
        if (passthrough != 0) set_int(configuration, "setPassthroughMode:", 0);
    }

    resolving_output = output;
    resolving_input = input;
    resolved = original_resolve_connection(self, selector);

    if (!resolved && is_video(input)) {
        id format = context_video_format(output, input);
        if (format == NULL) format = fallback_video_format(input); // still: 4224x2376; movie/preview: 1654x1240

        if (format != NULL) {
            id req = requirements_for_format(format);
            install_requirements(input, req);
            if (attribute_of(output, "format") == NULL) install_requirements(output, req);
            install_format(input, format);
            if (attribute_of(output, "format") == NULL) install_format(output, format);

            resolved = original_resolve_connection(self, selector); // niech Apple dokończy
            if (!resolved) resolved = YES;                            // ostateczne wymuszenie
        }
    }
    resolving_output = NULL;
    resolving_input = NULL;

    if (passthrough > 0 && configuration != NULL) set_int(configuration, "setPassthroughMode:", passthrough);
    return resolved;
}
```

### 9.7 Pseudokod `format_by_resolving`

Zamiast mutować tablicę wołającego, dołóż nowe wymaganie:

```objc
static id
format_by_resolving(Class self, SEL selector, id requirements, BOOL print_errors)
{
    id format = original_format_by_resolving(self, selector, requirements, print_errors);

    if (format == NULL && requirements != NULL && [requirements isKindOfClass:[NSArray class]]) {
        id context = context_video_format(resolving_output, resolving_input);
        if (context != NULL) {
            id extra = requirements_for_format(context);
            if (extra != NULL) {
                id more = [requirements arrayByAddingObject:extra];
                format = original_format_by_resolving(self, selector, more, NO);
                if (format != NULL) {
                    say("hakios: cameracaptured: the [any] requirements resolved with %s\n", object_text(extra));
                }
            }
        }
    }
    return format;
}
```

---

## 10. Ryzyka i ograniczenia

- **Niezgodny pixel format.** Jeśli inne wymagania w tablicy mają listę pixel formatów, wybrany format musi być w przecięciu. W przeciwnym razie resolver zwróci NIL. Przed instalacją policz przecięcie `supportedPixelFormats` wszystkich wymagań i wybierz pierwszy wspólny (preferuj 420f).
- **Mismatch wymiarów.** Ustawianie formatu z outputu na input jest bezpieczne tylko dla połączeń passthrough-like. Dla node'ów transformujących (scaler, konwerter) output może mieć inny rozmiar niż input -- nie nadpisuj outputu, jeśli już ma format.
- **Media type.** `setFormat:` na wejściu metadanych z formatem wideo może asertować. Guard `[input mediaType]` jest konieczny.
- **Pule buforów.** `setFormat:` bez `resolvedFormat`/`requirements` może zostawić pulę nieprzygotowaną. Dlatego zmiana 2.
- **Wątki.** `resolving_output_format` jest zwykłym `static`; przy równoległym rozwiązywaniu grafów to wyścig. Użyj `__thread`.
- **Brak disassembly CMCapture.** Dokładna kolejność wywołań w Apple'owym `resolveCommonBufferFormat` nie jest potwierdzona; wniosek o "nie patrzy na istniejący format" opiera się na zachowaniu (v57: output 4224x2376, input ?, resolver NIL).

---

## 11. Plan testu v64 (do wykonania przez camera-savant)

Payload z `cam=5 cam_after=5`, bez zmian w alioth/alioth-integration. W logu sprawdzić:

1. `BWNodeConnection -resolveCommonBufferFormat = 0` -- **0 wystąpień**.
2. `BWGraph -_resolveFormats:error: 1, error none`.
3. `BWGraph -commitConfigurationWithID:N error: 1, error none`.
4. `the session running status 2, error 0`.
5. `AVCaptureSession -startRunning returned (running 1, ...)` i `DidStartRunning`.
6. `emitted from ...` -- pierwsze 60 buforów preview: wymiary 1654x1240 (lub inne zgodne z pipeline), pixel format 420f/420v, `image yes`.
7. Brak `nothing to force` i brak `-16831`/`-16401`.

Jeśli podgląd nadal czarny przy running 1, następny krok to `BWImageQueueSinkNode` / image queue, a nie formaty.

---

## 12. Załącznik: selektory i typy

| Selektor | Typ (oczekiwany) | Rola |
|---|---|---|
| `-[BWNodeConnection resolveCommonBufferFormat]` | `B@:` | rozwiązanie formatu dla połączenia |
| `-[BWNodeConnection _resolveCommonVideoBufferFormatForAttachedMediaKey:]` | `@@:@` | per-attached-media-key |
| `-[BWGraph _resolveFormats:]` | `B@:^@` lub `c@:^@` | globalne rozwiązanie |
| `-[BWGraph commitConfigurationWithID:error:]` | `B@:q^@` | commit konfiguracji |
| `-[BWGraph connectOutput:toInput:pipelineStage:deferredAttach:]` | `B44@0:8@16@24@32B40` | connect |
| `+[BWVideoFormat formatByResolvingRequirements:printErrors:]` | `@@:@B` | resolver |
| `+[BWVideoFormatRequirements formatRequirements]` | `@@:` | nowy requirements |
| `-[BWVideoFormatRequirements setWidth:]` | `v@:Q` | wymiary |
| `-[BWVideoFormatRequirements setHeight:]` | `v@:Q` | wymiary |
| `-[BWVideoFormatRequirements setSupportedPixelFormats:]` | `v@:@` | lista fourCC |
| `-[BWVideoFormatRequirements setPreferredPixelFormats:]` | `v@:@` | preferencje |
| `-[BWVideoFormatRequirements setSupportedColorSpaceProperties:]` | `v@:@` | color space |
| `-[BWVideoFormatRequirements setSupportedCacheModes:]` | `v@:@` | cache modes |
| `-[BWVideoFormatRequirements setMemoryPoolUseAllowed:]` | `v@:B` | pula |
| `-[BWNodeInput setFormat:]` | `v@:@` | format wejścia |
| `-[BWNodeOutput setFormat:]` | `v@:@` | format wyjścia |
| `-[BWNodeInput setFormatRequirements:]` | `v@:@` | requirements wejścia |
| `-[BWNodeOutput setFormatRequirements:]` | `v@:@` | requirements wyjścia |
| `-[BWNodeInput setPassthroughMode:]` | `v@:i` | passthrough |
| `-[BWNodeOutput setPassthroughMode:]` | `v@:i` | passthrough |
| `-[BWNodeInputMediaConfiguration setFormatRequirements:]` | `v@:@` | requirements per key |
| `-[BWNodeOutputMediaConfiguration setFormatRequirements:]` | `v@:@` | requirements per key |
| `-[BWNodeInputMediaProperties setResolvedFormat:]` | `v@:@` | rozwiązany format |
| `-[BWNodeOutputMediaProperties setResolvedFormat:]` | `v@:@` | rozwiązany format |

---

## 13. Lista 5 zmian do v64 (skrót)

1. **Nie pomijaj `STM -> SIC`; obsłuż `FileCoordinator -> VOM` tym samym mechanizmem** -- oba są połączeniami wideo, różnią się tylko źródłem formatu.
2. **Wybieraj format z kontekstu** (output -> properties -> input -> upstream -> attached media -> source), a twarde 1654x1240 zostaw jako ostatni fallback, logując źródło.
3. **Instaluj `BWVideoFormatRequirements` (width, height, supportedPixelFormats, color space, cache modes) na `formatRequirements` obu stron oraz `resolvedFormat` w media properties** -- nie tylko `setFormat:`.
4. **Guard na media type `'vide'` i per attached media key; użyj `_resolveCommonVideoBufferFormatForAttachedMediaKey:`; wątkowo przez `__thread`.**
5. **Po instalacji wołaj oryginalny resolver i przywróć passthrough**, a `YES` bez resolvera zostaw jako ostateczność; loguj, czy wymuszenie było potrzebne.

---

## 14. Ścieżki lokalne

- Źródło na serwerze: `/home/build/work/hakios-camera-savant/components/camera/src/inject_capture.c` (HEAD `695ae81d`).
- v63: commit `396636eb`.
- Logi: `C:\Users\misia\AppData\Local\Temp\opencode\camera-test\logdump-camera-v57.bin` ... `v63.bin`.
- Nagłówki: `C:\Users\misia\AppData\Local\Temp\opencode\ios26h\iOS26-Runtime-Headers-master\PrivateFrameworks\CMCapture.framework`.
- v63 dylib: wyjęty z `run27-camera-re-v63.bin` (ramdisk `lib/libhakios-capture.dylib`).
